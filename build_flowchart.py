from PIL import Image, ImageDraw, ImageFont
from pathlib import Path
import math

OUT = Path('flowchart_control.png')
W, H = 1800, 980
img = Image.new('RGB', (W, H), 'white')
d = ImageDraw.Draw(img)

FONT = r'C:\\Windows\\Fonts\\msyh.ttc'
FONT_B = r'C:\\Windows\\Fonts\\msyhbd.ttc'
font = ImageFont.truetype(FONT, 30)
font_small = ImageFont.truetype(FONT, 25)
font_title = ImageFont.truetype(FONT_B, 38)
font_caption = ImageFont.truetype(FONT, 24)

BLACK = (0, 0, 0)
GRAY = (80, 80, 80)
LIGHT = (242, 242, 242)


def centered_text(box, text, fnt, fill=BLACK, gap=5):
    x0, y0, x1, y1 = box
    lines = text.split('\n')
    heights = [d.textbbox((0, 0), line, font=fnt)[3] for line in lines]
    total = sum(heights) + gap * (len(lines) - 1)
    y = (y0 + y1 - total) / 2
    for line, h in zip(lines, heights):
        bb = d.textbbox((0, 0), line, font=fnt)
        x = (x0 + x1 - (bb[2] - bb[0])) / 2
        d.text((x, y), line, font=fnt, fill=fill)
        y += h + gap


def box(x, y, w, h, text, fill=LIGHT, fnt=font):
    d.rounded_rectangle((x, y, x + w, y + h), radius=18, outline=BLACK, width=3, fill=fill)
    centered_text((x, y, x + w, y + h), text, fnt)


def arrow(x1, y1, x2, y2, label=None, dashed=False):
    if dashed:
        steps = max(abs(x2 - x1), abs(y2 - y1)) // 18
        for i in range(0, steps, 2):
            a = i / steps
            b = min((i + 1) / steps, 1)
            xa, ya = x1 + (x2 - x1) * a, y1 + (y2 - y1) * a
            xb, yb = x1 + (x2 - x1) * b, y1 + (y2 - y1) * b
            d.line((xa, ya, xb, yb), fill=GRAY, width=3)
    else:
        d.line((x1, y1, x2, y2), fill=BLACK, width=3)
    ang = math.atan2(y2 - y1, x2 - x1)
    size = 14
    p1 = (x2 - size * math.cos(ang - 0.45), y2 - size * math.sin(ang - 0.45))
    p2 = (x2 - size * math.cos(ang + 0.45), y2 - size * math.sin(ang + 0.45))
    d.polygon([(x2, y2), p1, p2], fill=BLACK if not dashed else GRAY)
    if label:
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        d.text((mx + 8, my - 34), label, font=font_small, fill=GRAY)


d.text((W / 2 - 280, 24), '滚珠管道平衡系统控制流程图', font=font_title, fill=BLACK)

def poly_arrow(points, label=None, label_xy=None):
    d.line(points, fill=BLACK, width=3, joint='curve')
    x1, y1 = points[-2]
    x2, y2 = points[-1]
    ang = math.atan2(y2 - y1, x2 - x1)
    size = 14
    p1 = (x2 - size * math.cos(ang - 0.45), y2 - size * math.sin(ang - 0.45))
    p2 = (x2 - size * math.cos(ang + 0.45), y2 - size * math.sin(ang + 0.45))
    d.polygon([(x2, y2), p1, p2], fill=BLACK)
    if label:
        x, y = label_xy or ((x1 + x2) // 2, (y1 + y2) // 2)
        d.text((x, y), label, font=font_small, fill=GRAY)


# The main path is intentionally linear. One feedback arrow returns along the bottom edge.
box(60, 170, 300, 110, 'K230视觉输入\n位置、速度、时间戳')
box(410, 170, 300, 110, '数据有效性判断\n新帧、置信度、超时')
box(760, 170, 300, 110, '位置与速度估计\n低通滤波、差分')
box(1110, 170, 300, 110, '任务目标生成\n普通模式 / TASK 1 / 2 / 3', fill=(248, 248, 248), fnt=font_small)
box(1460, 170, 280, 110, '距离—速度规划\n参考速度与提前制动', fnt=font_small)

box(1460, 560, 280, 110, '外环控制\nP、I、速度反馈', fnt=font_small)
box(1110, 560, 300, 110, '目标角度处理\n限幅与变化率限制')
box(760, 560, 300, 110, '编码器角度内环\n实际角度跟踪')
box(410, 560, 300, 110, '步进电机\nDIR / STEP')
box(60, 560, 300, 110, '平台倾角变化\n改变滚珠运动')

arrow(360, 225, 410, 225)
arrow(710, 225, 760, 225)
arrow(1060, 225, 1110, 225)
arrow(1410, 225, 1460, 225)
arrow(1600, 280, 1600, 560, label='参考速度')
arrow(1460, 615, 1410, 615)
arrow(1110, 615, 1060, 615)
arrow(760, 615, 710, 615)
arrow(410, 615, 360, 615)
poly_arrow([(60, 615), (25, 615), (25, 225), (60, 225)], label='平台运动反馈', label_xy=(32, 390))
d.text((420, 305), '无效或超时：停机并等待新帧', font=font_small, fill=GRAY)
d.text((85, 900), '主控制路径从左到右、再从右到左；左侧单一反馈箭头回到下一轮视觉输入。', font=font_caption, fill=GRAY)
img.save(OUT, dpi=(300, 300))
print(OUT)
