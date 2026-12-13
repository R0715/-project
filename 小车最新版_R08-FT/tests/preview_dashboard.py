"""Optional localhost-only visual smoke test, using synthetic data and a fresh Chrome profile."""
from pathlib import Path
import sys
import subprocess
import tempfile
import shutil
import time

import numpy as np
import cv2
from test_navigation import report, Navigator, calibration, RunArchive, MjpegStreamServer, LINE, tangent
import mjpeg_server


def check(out):
    browser = shutil.which("google-chrome") or shutil.which("chromium") or (
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")
    out = Path(out).resolve()
    out.mkdir(exist_ok=True,parents=True)
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        nav = Navigator("observe",calibration(root/"example.json"))
        server = MjpegStreamServer("127.0.0.1",0)
        rec = RunArchive(root/"runs")
        server.navigator,server.archive = nav,rec
        image = np.full((480,640,3),220,np.uint8)
        cv2.line(image,(280,470),(480,90),(30,30,30),25)
        cv2.putText(image,"SIMULATION  /  R08", (24,46),0,.8,(20,90,60),2)
        jpeg = server.update(image)
        server.update_vision_status(dict(camera=True,tx=False,fps=25.,valid=1,off=14,seq=10))
        for i in range(90):
            nav.receive(report(i*40,100*i,100*i,255 if not i else 24),i*.04)
            nav.pose[:2] = LINE[i*2]
            nav.pose[2] = tangent(i*2)
            nav.progress = i*2
            nav.history[-1][1:3] = list(nav.pose[:2])
            if i==58:
                nav.obstacles.append(dict(x=4190,y=630,confirmed=True,section=1))
                nav.n_obstacle=1
                nav.receive('CHECK_RAW=300/120/500 WHY=NEAR_F')
            if i==78:
                nav.receive('VERIFY_EXIT=OK')
            if i%4==0:
                rec.push(i*.04,image,dict(nav.snapshot(i*.04),raw_frame=True,ribbon=[[140,235],[240,45]],valid=1,offset=14))
        nav.receive("STOP FINISH")
        rec.push(3.75,image,dict(nav.snapshot(3.75),raw_frame=True))
        rec.close()
        assert not rec.error
        nav.web_modes=True
        server.start()
        try:
            # Chrome CLI waits forever for a multipart stream to finish.
            # Serve the same test JPEG once from the recording.
            still = '/runs/'+rec.keys()[0]+'/0'
            html = mjpeg_server._DASHBOARD_HTML.replace('</body>',
                """<script>const img=document.querySelector('#cam');
                Object.defineProperty(img,'src',{set(url){img.setAttribute('src',
                    url==='/stream.mjpg'?'""" + still + """':url)}})</script></body>""")
            for page,width,height,action in [
                    ("overview",1320,1580,""),
                    ("switch",1320,1540,"document.getElementById('visionMode').click()"),
                    ("mobile",430,1100,"document.getElementById('zoom').click()"),
                    ("history",1250,1260,"document.getElementById('history').click();setTimeout(()=>document.getElementById('next').click(),700)"),
                    ("raw",1250,1260,"document.getElementById('history').click();setTimeout(()=>document.getElementById('marks').click(),700)")]:
                nav.receive("STOP FINISH")
                # Simulated localhost UART only. Never operate a live vehicle.
                mjpeg_server._DASHBOARD_HTML=html.replace('</body>',
                    '<script>window.addEventListener("DOMContentLoaded",()=>setTimeout(()=>{'+action+
                    '},300))</script></body>')
                subprocess.run([browser,'--headless','--disable-gpu','--no-first-run',
                    '--disable-background-networking','--disable-sync','--no-default-browser-check',
                    '--user-data-dir='+str(root/page),'--virtual-time-budget=2000',
                    '--window-size=%d,%d'%(width,height),'--screenshot='+str(out/(page+'.png')),
                    'http://127.0.0.1:%d/'%server._server.server_port],timeout=20,check=True,stderr=subprocess.DEVNULL)
                if page=='switch':
                    assert nav.mode=='live'
            assert nav.mode=='live'
        finally:
            server.stop()
            mjpeg_server._DASHBOARD_HTML=html


if __name__=='__main__':
    check(sys.argv[1])

