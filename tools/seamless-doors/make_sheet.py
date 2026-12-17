# Joins a run's frames into one sheet: python make_sheet.py <dir> <name>...
# Takes <name>.png and <name>_walkN.png (run_test.ps1), or <name>_N.jpg (run_auto.ps1).
import os
import sys
from PIL import Image
d = sys.argv[1]
for n in sys.argv[2:]:
    names = [f'{d}/{n}.png'] if os.path.exists(f'{d}/{n}.png') else []
    for pattern in ('{}_walk{}.png', '{}_{}.jpg'):
        i = 1
        while os.path.exists(f'{d}/' + pattern.format(n, i)):
            names.append(f'{d}/' + pattern.format(n, i))
            i += 1
    ims = [Image.open(x).convert('RGB') for x in names]
    cols = 4
    rows = (len(ims) + cols - 1) // cols
    w, h = ims[0].size; tw, th = w // 3, h // 3
    sheet = Image.new('RGB', (tw * cols, th * rows))
    for i, im in enumerate(ims):
        sheet.paste(im.resize((tw, th)), ((i % cols) * tw, (i // cols) * th))
    sheet.save(f'{d}/{n}_sheet.png')
