
import cv2, torch, numpy as np, threading, time
from typing import List, Optional
from ultralytics import YOLO
from quanser.multimedia import Video3D, Video3DStreamType, ImageFormat, ImageDataType, MediaError

# ---- config ----
DEVICE_ID = "0"
WIDTH, HEIGHT, FPS = 640, 480, 30.0
WEIGHTS, CONF, IMGSZ = r"best.pt", 0.2, 384

# ---- model (load once) ----
_DEVICE = 0 if torch.cuda.is_available() else "cpu"
_HALF = _DEVICE != "cpu"
_MODEL = YOLO(WEIGHTS)
_names = _MODEL.names
if isinstance(_names, dict):
    _BID = next((int(k) for k, v in _names.items() if str(v).lower() == "green box"), None)
else:
    _BID = next((i for i, v in enumerate(_names) if str(v).lower() == "green box"), None)
if _BID is None:
    raise RuntimeError("Class 'green box' not found in model names.")
if _DEVICE != "cpu":
    _MODEL.predict(np.zeros((IMGSZ, IMGSZ, 3), dtype=np.uint8),
                   imgsz=IMGSZ, device=_DEVICE, half=_HALF, verbose=False)  # warmup

# ---- background capture state ----
_v3d: Optional[Video3D] = None
_stream = None
_frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
_lock = threading.Lock()
_stop = threading.Event()
_thr: Optional[threading.Thread] = None

def start_bg():
    """Start camera capture in background (idempotent)."""
    global _thr
    if _thr and _thr.is_alive():
        return
    _open()
    _stop.clear()
    _thr = threading.Thread(target=_loop, daemon=True)
    _thr.start()

def stop_bg():
    """Stop background capture and close camera."""
    _stop.set()
    if _thr:
        _thr.join(timeout=2.0)
    _close()

def get_loc_int() -> List[int]:
    """Return [cx,cy,x1,y1,x2,y2] of best yellow box from latest frame, or []."""
    with _lock:
        img = _frame.copy()
    r = _MODEL.predict(
        img, imgsz=IMGSZ, conf=CONF, iou=0.45,
        classes=[_BID], max_det=10, device=_DEVICE, half=_HALF, verbose=False
    )[0]
    if r.boxes is None or len(r.boxes) == 0:
        return []
    i = int(r.boxes.conf.argmax().item())
    x1, y1, x2, y2 = map(int, r.boxes.xyxy[i].tolist())
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    return [WIDTH/2-cx, HEIGHT/2- cy,cx,cy]

# ---- internals ----
def _open():
    global _v3d, _stream
    _v3d = Video3D(DEVICE_ID)
    _stream = _v3d.stream_open(
        Video3DStreamType.COLOR, 0, FPS, WIDTH, HEIGHT,
        ImageFormat.ROW_MAJOR_INTERLEAVED_BGR, ImageDataType.UINT8
    )
    _v3d.start_streaming()

def _close():
    global _v3d, _stream
    try:
        if _v3d: _v3d.stop_streaming()
    except Exception: pass
    try:
        if _stream: _stream.close()
    except Exception: pass
    try:
        if _v3d: _v3d.close()
    except Exception: pass
    _v3d = None
    _stream = None

def _loop():
    while not _stop.is_set():
        try:
            f = _stream.get_frame()
            if f is None:
                time.sleep(0.001); continue
            with _lock:
                f.get_data(_frame)
            f.release()
        except MediaError:
            continue

if __name__ == "__main__":
    # quick demo: start, poll a few times, stop
    start_bg()
    print(get_loc_int())
    time.sleep(3)
    print(get_loc_int())
    time.sleep(3)
    print(get_loc_int())
    time.sleep(3)
    stop_bg()