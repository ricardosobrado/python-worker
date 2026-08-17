#!/usr/bin/env python3
"""Browser contract for production physical renderer entry point."""
import asyncio, math, os, tempfile
from pathlib import Path
from playwright.async_api import async_playwright
from cameras.base import BaseCamera
from physical_camera import RoutePath, PhysicalCameraTrajectory, CHASE_POLICY, WIDE_POLICY

async def main():
    text=Path('/scripts/gpx_flyover/flyover.html').read_text().replace('{{MAPTILER_KEY}}',os.environ['MAPTILER_KEY'])
    lat,lon=41.1,-8.6; points=[(lat,lon,100.)]
    for i in range(401):
        lat,lon=BaseCamera.offset_point(lat,lon,0 if i<200 else 90,1); points.append((lat,lon,100.))
    route=RoutePath(points)
    frames=[PhysicalCameraTrajectory(route,p).build_frames([0,200])[-1] for p in (CHASE_POLICY,WIDE_POLICY)]
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/'flyover.html'; path.write_text(text)
        async with async_playwright() as pw:
            browser=await pw.chromium.launch(); page=await browser.new_page()
            await page.goto(f'file://{path}',wait_until='domcontentloaded'); await page.wait_for_function('window.mapReady === true',timeout=30000)
            assert await page.evaluate("typeof map.calculateCameraOptionsFromTo === 'function' && typeof window.setPhysicalCameraFrame === 'function'")
            for frame in frames:
                await page.evaluate('frame => window.setPhysicalCameraFrame(frame)',frame); result=await page.evaluate('window.getPhysicalCameraDiagnostics()')
                for state in ('calculated','actual'):
                    assert all(math.isfinite(v) for v in result[state]['center']+[result[state]['zoom'],result[state]['bearing'],result[state]['pitch']])
                assert result['flags']['pitch_clamped'] is False
                for key in ('zoom','bearing','pitch'): assert math.isclose(result['actual'][key],result['calculated'][key],abs_tol=1e-6)
            for bad in ({'camera_lon':float('nan'),'camera_lat':0,'camera_altitude':1,'target_lon':0,'target_lat':0,'target_altitude':1},{'camera_lon':181,'camera_lat':0,'camera_altitude':1,'target_lon':0,'target_lat':0,'target_altitude':1}):
                try: await page.evaluate('frame => window.setPhysicalCameraFrame(frame)',bad)
                except Exception: pass
                else: raise AssertionError('invalid physical frame was accepted')
            await browser.close()
    print('Physical renderer browser contract passed.')
asyncio.run(main())
