import sys,time,os,json
sys.path.insert(0,os.getcwd())
import cv2
from lidar_system.camera import AsiCamera,AsiImgType,demosaic_bayer
from pathlib import Path
cv2.setNumThreads(1)
def publish(img,name='live'):
    tmp='console/%s.tmp.jpg'%name
    cv2.imwrite(tmp,cv2.resize(img,(876,662)),[1,83])
    os.replace(tmp,'console/%s.jpg'%name)
if __name__=='__main__':
    with AsiCamera.open() as cam:
        cam.set_roi(width=4656,height=3520,img_type=AsiImgType.RAW8)
        while not Path('console/pause').exists():
            gain,ms=json.loads(Path('console/preview.json').read_text())
            cam.set_gain(int(gain))
            raw=cam.capture_snap(exposure_us=int(ms*1000),timeout_s=2).data
            publish(demosaic_bayer(raw,cam.info.bayer_pattern))
