"""Regression checks for new-recording parser; no real exiD data required."""
import io
import numpy as np
from tools import stage7_cv_calibration as cv

def test_missing_lanelet_preserves_frame_alignment(monkeypatch):
    rows=[]
    for i in range(201):
        row=['0']*21
        row[1]='1';row[13]='10';row[17]=str(i*.4);row[20]='7' if i else ''
        rows.append(','.join(row))
    payload=('header\n'+'\n'.join(rows)).encode()
    class Archive:
        def __init__(self,path):pass
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def open(self,name):return io.BytesIO(payload)
    monkeypatch.setattr(cv,'ZipFile',Archive)
    monkeypatch.setattr(cv,'_recording_meta',lambda a,r:{'locationId':'0','frameRate':'25'})
    monkeypatch.setattr(cv,'_target_lanelets',lambda a,l:{7})
    result=cv.process_recording(('unused',55))
    # t0 missing is ineligible; t1 retained, with exact seven-second endpoint.
    assert result.absolute_error_m.shape==(1,7)
    assert np.max(result.absolute_error_m)<1e-12
