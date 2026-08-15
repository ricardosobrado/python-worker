import asyncio
import os
import tempfile
from pathlib import Path

from playwright.async_api import async_playwright


async def main():

    html_template = Path(
        "/scripts/gpx_flyover/flyover.html"
    ).read_text(
        encoding="utf-8"
    )

    maptiler_key = os.environ.get(
        "MAPTILER_KEY"
    )

    if not maptiler_key:
        raise RuntimeError(
            "MAPTILER_KEY environment variable "
            "is not set"
        )

    html_content = html_template.replace(
        "{{MAPTILER_KEY}}",
        maptiler_key,
    )

    temp_dir = tempfile.TemporaryDirectory()

    html_path = (
        Path(temp_dir.name)
        / "flyover.html"
    )

    html_path.write_text(
        html_content,
        encoding="utf-8",
    )

    async with async_playwright() as playwright:

        browser = await playwright.chromium.launch()

        page = await browser.new_page(
            viewport={
                "width": 1280,
                "height": 720,
            }
        )

        page.on(
            "console",
            lambda message:
                print(
                    f"[BROWSER CONSOLE] "
                    f"{message.type}: "
                    f"{message.text}"
                ),
        )

        page.on(
            "pageerror",
            lambda error:
                print(
                    f"[PAGE ERROR] {error}"
                ),
        )

        page.on(
            "requestfailed",
            lambda request:
                print(
                    f"[REQUEST FAILED] "
                    f"{request.url} "
                    f"-> "
                    f"{request.failure}"
                ),
        )

        print(
            "Opening:",
            html_path,
        )

        await page.goto(
            f"file://{html_path}",
            wait_until="domcontentloaded",
        )

        print("HTML loaded.")

        await page.wait_for_function(
            "window.mapReady === true",
            timeout=30000,
        )

        print("Map is ready.")

        result = await page.evaluate(
            """
                () => {
                        window.setCameraFrame(
                        21.0100,
                        52.2300,
                        250,
                        21.0120,
                        52.2320,
                        130,
                        130,
                        42
                        );

                        return {
                          center: map.getCenter().toArray(),
                          zoom: map.getZoom(),
                          bearing: map.getBearing(),
                          pitch: map.getPitch()
                        };
                      }
            """
        )

        print(
            "Camera test result:",
            result
        )

        if result["pitch"] != 42:
            raise AssertionError(
                "MapLibre did not apply "
                "the requested camera pitch."
            )

        if result["bearing"] != 130:
            raise AssertionError(
                "MapLibre did not apply "
                "the requested camera bearing."
            )

        await browser.close()

    temp_dir.cleanup()


asyncio.run(main())
