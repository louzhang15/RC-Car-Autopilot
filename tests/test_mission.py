"""Exercise real browser rendering and storage, advancing the animation clock deterministically."""
from pathlib import Path
import os
from playwright.sync_api import sync_playwright

URL = (Path(__file__).resolve().parents[1] / 'phone' / 'mission.html').as_uri()
with sync_playwright() as pw:
    browser = (pw.webkit.launch(executable_path=os.environ['ROVER_WEBKIT'])
               if 'ROVER_WEBKIT' in os.environ else pw.chromium.launch(channel='chrome'))
    page = browser.new_page(viewport=dict(width=393, height=852))
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.add_init_script("""
        let timestamp=0, queued=[];
        performance.now=()=>timestamp;
        window.requestAnimationFrame=f=>queued.push(f);
        window.advance=(count,dt=100)=>{
          for(let i=0;i<count;i++){
            timestamp+=dt;
            const frames=queued;queued=[];
            frames.forEach(f=>f(timestamp));
          }
        };
    """)
    page.goto(URL)
    def click(name):
        page.evaluate("name=>document.getElementById(name).click()", name)

    def latest():
        return page.evaluate("JSON.parse(localStorage.getItem('rover.bench.v1'))[0]")

    for i in range(10):
        page.evaluate("i=>document.querySelector('select').selectedIndex=i", i%3)
        click('start')
        page.evaluate("advance(130)")
        report = latest()
        assert report['outcome']=='completed', report['outcome']
        assert report['snapshot'].startswith("data:image/png;base64,")
        assert report['completed']==['outbound','checking','capture','returning','parking']
        assert page.evaluate("distance(pose,room.home)<.001 && headingError(pose,room.home)<.001")
    print('10 simulated missions completed from 3 starts')
    for control, outcome in [('block','path_blocked'),('lose','localization_lost'),('stop','operator_canceled')]:
        for step in ('outbound','checking','capture','returning','parking'):
            click('start')
            page.evaluate("s=>{for(let i=0;i<130 && active && active.report.step!==s;i++)advance(1)}",step)
            click(control)
            before = latest()
            page.evaluate("advance(150)")
            assert before == latest() and before['outcome']==outcome and before['interruptedStep']==step
            assert bool(before.get('snapshot'))==(step in ('returning','parking'))
    click('start')
    page.evaluate('advance(1,600)')
    assert latest()['outcome']=='interrupted'
    click('start')
    page.reload()
    assert latest()['outcome']=='interrupted' and page.evaluate('active===null')
    assert page.evaluate('reports.length===10')
    page.evaluate("() => { HTMLCanvasElement.prototype.toDataURL=()=>{throw Error('forced failure')} }")
    click('start')
    page.evaluate("advance(130)")
    assert latest()['outcome']=='capture_failed'
    assert not errors,errors
    print('15 stop cases, stalled frame, reload, report retention and capture failure passed')
    browser.close()
