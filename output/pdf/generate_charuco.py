"""Generate an A4 ChArUco print sheet. Requires OpenCV 4.11+, Pillow, ReportLab.

Install in a fresh environment:
    python -m pip install opencv-contrib-python-headless==4.11.0.86 reportlab pillow
Run:
    python generate_charuco.py
Outputs are written alongside this script.
"""

import json
from pathlib import Path

import cv2
from PIL import Image
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen import canvas


def main():
    output = Path(__file__).resolve().parent
    stem = "charuco_A4_5x7_30mm_22mm_DICT_4X4_50"
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard((5, 7), 0.030, 0.022, dictionary)
    # 900 pixels per square: marker = 660 pixels, 110 pixels per marker module.
    image = board.generateImage((4500, 6300), marginSize=0, borderBits=1)
    png = output / f"{stem}.png"
    Image.fromarray(image).save(png, dpi=(762, 762))

    pdf = output / f"{stem}.pdf"
    page = canvas.Canvas(str(pdf), pagesize=A4)
    page.setTitle("A4 ChArUco - 5x7 - 30 mm squares - 22 mm markers")
    page.setFont("Helvetica-Bold", 14)
    page.drawCentredString(105 * mm, 281 * mm, "ChArUco Calibration Board")
    page.setFont("Helvetica", 9)
    page.drawCentredString(105 * mm, 274 * mm,
                          "5 x 7 squares | square: 30 mm | marker: 22 mm | DICT_4X4_50")
    page.drawCentredString(105 * mm, 268 * mm,
                          "A4 portrait | Print at ACTUAL SIZE / 100% | Disable fit-to-page")
    page.drawImage(ImageReader(Image.fromarray(image)), 30 * mm, 43.5 * mm,
                   width=150 * mm, height=210 * mm)
    page.setLineWidth(0.5)
    page.line(80 * mm, 25 * mm, 130 * mm, 25 * mm)
    for x in (80, 130):
        page.line(x * mm, 23 * mm, x * mm, 27 * mm)
    page.setFont("Helvetica", 9)
    page.drawCentredString(105 * mm, 19 * mm, "Check: this line must measure 50 mm")
    page.drawCentredString(105 * mm, 12 * mm,
                          "Verify board width = 150 mm and height = 210 mm. Mount flat.")
    page.showPage()
    page.save()

    config = {
        "squares_x": 5,
        "squares_y": 7,
        "square_length_m": 0.030,
        "marker_length_m": 0.022,
        "dictionary": "DICT_4X4_50",
        "marker_ids": board.getIds().reshape(-1).tolist(),
        "marker_border_bits": 1,
        "legacy_pattern": False,
        "opencv_version": cv2.__version__,
        "page_mm": [210, 297],
        "pattern_mm": [150, 210],
        "print_scale_percent": 100,
        "note": "Measure the printed board; dimensions above are nominal.",
    }
    (output / f"{stem}.json").write_text(json.dumps(config, indent=2) + "\n")
    print(pdf)
    print(f"OpenCV {cv2.__version__}: {len(board.getIds())} markers, "
          f"{len(board.getChessboardCorners())} ChArUco corners")


if __name__ == "__main__":
    main()
