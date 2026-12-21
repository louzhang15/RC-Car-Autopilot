"""Run python tests/test_phone.py with Chrome and pip install playwright pillow."""

import io
from pathlib import Path
import unittest

from PIL import Image, ImageDraw
from playwright.sync_api import expect, sync_playwright


APP = Path(__file__).resolve().parents[1] / "phone" / "index.html"


def photo(*centers, size=(320, 180)):
    frame = Image.new("RGB", size, "#454545")
    draw = ImageDraw.Draw(frame)
    for x in centers:
        y = frame.height // 2
        draw.rectangle((x - 16, y - 16, x + 16, y + 16), fill="#ff2288")
    data = io.BytesIO()
    frame.save(data, format="PNG")
    return {"name": "marker.png", "mimeType": "image/png", "buffer": data.getvalue()}


class PhoneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        playwright = sync_playwright().start()
        cls.addClassCleanup(playwright.stop)
        cls.browser = playwright.chromium.launch(
            channel="chrome",
            args=["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"],
        )
        cls.addClassCleanup(cls.browser.close)

    def setUp(self):
        self.page = self.browser.new_page(
            viewport={"width": 393, "height": 852}, is_mobile=True, has_touch=True
        )
        self.addCleanup(self.page.context.close)
        self.errors = []
        self.page.on("pageerror", lambda error: self.errors.append(str(error)))
        self.page.goto(APP.as_uri())
        self.mode = self.page.locator("#mode")
        self.hint = self.page.locator("#hint")
        expect(self.mode).to_have_text("Simulation")

    def tearDown(self):
        self.assertEqual(self.errors, [])

    def check_photo(self, image, hint):
        # Photo mode initially clears the hint. Wait for actual decoding and
        # canvas paint before accepting a negative detection.
        with self.page.expect_file_chooser() as chooser:
            self.page.locator("#photo").click()
        chooser.value.set_files(image)
        expect(self.mode).to_have_text("Photo")
        self.page.wait_for_function("""() => document.querySelector('canvas')
            .getContext('2d').getImageData(145, 75, 1, 1).data[3] > 0""", timeout=3000)
        expect(self.hint).to_have_text(hint)

    def test_marker(self):
        self.check_photo(photo(42), "Left")
        self.check_photo(photo(), "No lock")
        self.check_photo(photo(160), "Centered")
        self.check_photo(photo(42, 278), "No lock")
        self.check_photo(photo(278), "Right")
        self.check_photo(photo(90, size=(180, 320)), "Centered")

    def start_camera(self):
        self.page.locator("#camera").click()
        expect(self.mode).to_have_text("Camera")
        self.page.wait_for_function("document.querySelector('video').currentTime > 0")
        track = self.page.evaluate_handle("document.querySelector('video').srcObject.getVideoTracks()[0]")
        self.assertEqual(track.evaluate("t => t.readyState"), "live")
        return track

    def check_released(self, track):
        expect(self.mode).to_have_text("Paused")
        expect(self.hint).to_have_text("No lock")
        self.assertEqual(track.evaluate("t => t.readyState"), "ended")
        self.assertIsNone(self.page.locator("video").evaluate("v => v.srcObject"))

    def test_pause_and_resume(self):
        track = self.start_camera()
        self.page.locator("#pause").click()
        self.check_released(track)
        self.page.locator("#pause").click()
        expect(self.mode).to_have_text("Simulation")

    def test_hidden(self):
        track = self.start_camera()
        self.page.evaluate("""() => {
            Object.defineProperty(document, 'hidden', {value: true})
            Object.defineProperty(document, 'visibilityState', {value: 'hidden'})
            document.dispatchEvent(new Event('visibilitychange'))
        }""")
        self.check_released(track)

    def test_stalled_camera(self):
        track = self.start_camera()
        self.page.locator("video").evaluate("v => v.pause()")
        self.check_released(track)

    def test_rotation(self):
        track = self.start_camera()
        self.page.evaluate("window.dispatchEvent(new Event('orientationchange'))")
        self.check_released(track)

    def test_photo_export(self):
        self.check_photo(photo(42), "Left")
        self.check_photo(photo(278), "Right")
        with self.page.expect_download() as download:
            self.page.locator("#save").click()
        expect(self.mode).to_have_text("Paused")
        lines = download.value.path().read_bytes().decode("ascii")
        # The latest photo is its own session. No earlier frame may leak in.
        self.assertRegex(lines, r"\AV1,0,[1-9][0-9]{2},1\nV1,1,0,0\n\Z")

    def test_permission_denied(self):
        self.page.evaluate("""() => {
            navigator.mediaDevices.getUserMedia = async () => {
                throw new DOMException('Denied', 'NotAllowedError')
            }
        }""")
        self.page.locator("#camera").click()
        expect(self.mode).to_have_text("Paused")
        expect(self.hint).to_have_text("No lock")
        expect(self.page.locator("#note")).not_to_be_empty()

    def test_layout(self):
        for width, height in [(320, 568), (393, 852), (852, 393), (852, 320)]:
            with self.subTest(width=width, height=height):
                self.page.set_viewport_size({"width": width, "height": height})
                self.assertLessEqual(self.page.evaluate("document.documentElement.scrollWidth"), width)
                for selector in ["canvas", "#hint", "#camera", "#pause", "#photo"]:
                    element = self.page.locator(selector)
                    expect(element).to_be_visible()
                    if width >= 393:
                        expect(element).to_be_in_viewport(ratio=0.99)


if __name__ == "__main__":
    unittest.main(verbosity=2)
