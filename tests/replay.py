"""Replay actual tracker downloads against the C++ host receiver, one session per photo."""
import os
import subprocess
import sys
from pathlib import Path
from playwright.sync_api import expect, sync_playwright
from test_phone import photo, APP

receiver = Path(sys.argv[1]).resolve()
subprocess.run([receiver], check=True)
with sync_playwright() as pw:
    browser = (pw.webkit.launch(executable_path=os.environ["ROVER_WEBKIT"])
               if "ROVER_WEBKIT" in os.environ else pw.chromium.launch(channel="chrome"))
    page = browser.new_page(**pw.devices["iPhone 15"])
    page.goto(APP.as_uri())
    for x, hint in [(42,"Left"), (160,"Centered"), (278,"Right")]:
        page.locator("#photo").click()
        page.locator("input").set_input_files(photo(x))
        expect(page.locator("#hint")).to_have_text(hint)
        page.wait_for_function("mode==='Photo' && count===1")
        with page.expect_download() as event:
            page.locator("#save").click()
        data = event.value.path().read_bytes()
        run = subprocess.run([receiver,"--stdin"],input=b"ARM\n"+data+b"V1,2,17,1\n",
                             capture_output=True,check=True)
        lines = run.stdout.decode("ascii").splitlines()
        steer = int(data.split(b",")[2])
        assert (steer < -500, abs(steer)<10, steer>500)[["Left","Centered","Right"].index(hint)]
        assert lines == ["ARMED,0,0", f"HINT,{steer},0", "LOST,0,0", "LOCKED,0,0"],lines
        print(hint,lines)
    browser.close()
