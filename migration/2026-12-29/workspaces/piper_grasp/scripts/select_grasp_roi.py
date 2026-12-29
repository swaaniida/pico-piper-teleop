import json
from pathlib import Path
import cv2

folder = Path.home() / "piper_grasp/captures/latest"
image = cv2.imread(str(folder / "color.png"))

if image is None:
    raise RuntimeError("color.png를 읽을 수 없습니다.")

print("물체를 드래그해서 선택하고 Enter 또는 Space를 누르세요.")

roi = cv2.selectROI(
    "Select target object - ENTER to confirm",
    image,
    showCrosshair=True,
    fromCenter=False,
)
cv2.destroyAllWindows()

x, y, w, h = map(int, roi)

if w <= 0 or h <= 0:
    raise RuntimeError("ROI 선택이 취소됐습니다.")

data = {
    "x": x,
    "y": y,
    "width": w,
    "height": h,
}

(folder / "roi.json").write_text(
    json.dumps(data, indent=2)
)

print("Selected ROI:", data)
