from pathlib import Path
import hashlib
import re
import matplotlib.pyplot as plt
from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Inches, Pt, RGBColor


ROOT = Path(__file__).resolve().parent
OUTPUT = Path(r"C:\Users\Ivan\Desktop\考核报告_含视觉版.docx")


def set_cell_shading(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = tc_pr.find(qn("w:shd"))
    if shd is None:
        shd = OxmlElement("w:shd")
        tc_pr.append(shd)
    shd.set(qn("w:fill"), fill)


def set_cell_margins(cell, top=100, start=120, bottom=100, end=120):
    tc = cell._tc
    tc_pr = tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for m, v in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = tc_mar.find(qn(f"w:{m}"))
        if node is None:
            node = OxmlElement(f"w:{m}")
            tc_mar.append(node)
        node.set(qn("w:w"), str(v))
        node.set(qn("w:type"), "dxa")


def set_table_borders(table, color="7F7F7F", size="4"):
    tbl = table._tbl
    tbl_pr = tbl.tblPr
    borders = tbl_pr.first_child_found_in("w:tblBorders")
    if borders is None:
        borders = OxmlElement("w:tblBorders")
        tbl_pr.append(borders)
    for edge in ("top", "left", "bottom", "right", "insideH", "insideV"):
        tag = f"w:{edge}"
        element = borders.find(qn(tag))
        if element is None:
            element = OxmlElement(tag)
            borders.append(element)
        element.set(qn("w:val"), "single")
        element.set(qn("w:sz"), size)
        element.set(qn("w:space"), "0")
        element.set(qn("w:color"), color)


def set_run_font(run, name="宋体", size=12, bold=False, italic=False, color="000000"):
    run.font.name = name
    rfonts = run._element.get_or_add_rPr().rFonts
    rfonts.set(qn("w:ascii"), "Times New Roman")
    rfonts.set(qn("w:hAnsi"), "Times New Roman")
    rfonts.set(qn("w:eastAsia"), name)
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = RGBColor.from_string(color)


def set_paragraph_format(p, before=0, after=0, line=1.5, first_line=True):
    fmt = p.paragraph_format
    fmt.space_before = Pt(before)
    fmt.space_after = Pt(after)
    fmt.line_spacing = line
    if first_line:
        fmt.first_line_indent = Cm(0.74)


def add_page_number(paragraph):
    paragraph.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    run = paragraph.add_run("")
    set_run_font(run, size=10.5, color="000000")
    fld_char1 = OxmlElement("w:fldChar")
    fld_char1.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = "PAGE"
    fld_char2 = OxmlElement("w:fldChar")
    fld_char2.set(qn("w:fldCharType"), "end")
    run._r.append(fld_char1)
    run._r.append(instr)
    run._r.append(fld_char2)


def add_body(doc, text, bold_lead=None):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    set_paragraph_format(p)
    if bold_lead and text.startswith(bold_lead):
        r = p.add_run(bold_lead)
        set_run_font(r, bold=True)
        r2 = p.add_run(text[len(bold_lead):])
        set_run_font(r2)
    else:
        r = p.add_run(text)
        set_run_font(r)
    return p


def add_bullet(doc, text):
    p = doc.add_paragraph(style="List Bullet")
    p.paragraph_format.left_indent = Cm(0.74)
    p.paragraph_format.first_line_indent = Cm(-0.4)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.line_spacing = 1.15
    r = p.add_run(text)
    set_run_font(r)
    return p


FORMULA_DIR = ROOT / "formula_assets"
FORMULA_DIR.mkdir(exist_ok=True)


def render_formula(latex):
    expr = latex if latex.startswith("$") else "$" + latex
    if not expr.endswith("$"):
        expr += "$"
    expr = re.sub(r"\\ge(?![A-Za-z])", r"\\geq", expr)
    expr = re.sub(r"\\le(?![A-Za-z])", r"\\leq", expr)
    expr = expr.replace("\\land", "\\wedge")
    key = hashlib.sha1(expr.encode("utf-8")).hexdigest()[:12]
    path = FORMULA_DIR / f"formula_{key}.png"
    if not path.exists():
        plt.rcParams["mathtext.fontset"] = "stix"
        width = min(6.2, max(2.4, 0.075 * len(expr) + 1.2))
        fig = plt.figure(figsize=(width, 0.72), dpi=220)
        fig.patch.set_alpha(0)
        fig.text(0.5, 0.5, expr, ha="center", va="center", fontsize=17, color="black")
        fig.savefig(path, dpi=300, bbox_inches="tight", pad_inches=0.05, transparent=True)
        plt.close(fig)
    return path


def add_formula(doc, latex, explanation=None):
    image_path = render_formula(latex)
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(3)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.line_spacing = 1.0
    p.add_run().add_picture(str(image_path))
    if explanation:
        q = doc.add_paragraph()
        q.alignment = WD_ALIGN_PARAGRAPH.CENTER
        q.paragraph_format.space_after = Pt(5)
        rr = q.add_run(explanation)
        set_run_font(rr, size=10.5, color="555555")
    return p


def add_table(doc, headers, rows, widths=None):
    table = doc.add_table(rows=1, cols=len(headers))
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    set_table_borders(table)
    hdr = table.rows[0].cells
    for i, h in enumerate(headers):
        hdr[i].text = ""
        hdr[i].vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        set_cell_shading(hdr[i], "E7E7E7")
        set_cell_margins(hdr[i])
        p = hdr[i].paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(0)
        r = p.add_run(h)
        set_run_font(r, bold=True, size=10.5)
    for row_idx, row in enumerate(rows):
        cells = table.add_row().cells
        for i, value in enumerate(row):
            cells[i].text = ""
            cells[i].vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            set_cell_margins(cells[i])
            p = cells[i].paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.1
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if i == 0 else WD_ALIGN_PARAGRAPH.LEFT
            r = p.add_run(str(value))
            set_run_font(r, size=10.5)
    if widths:
        for row in table.rows:
            for i, width in enumerate(widths):
                row.cells[i].width = Cm(width)
    doc.add_paragraph().paragraph_format.space_after = Pt(1)
    return table


def add_heading(doc, text, level=1):
    p = doc.add_paragraph(style=f"Heading {level}")
    p.paragraph_format.keep_with_next = True
    p.paragraph_format.space_before = Pt(6 if level == 1 else 3)
    p.paragraph_format.space_after = Pt(3)
    r = p.add_run(text)
    set_run_font(r, name="黑体", size=14 if level == 1 else 12, bold=True)
    return p


def add_source_note(doc, text):
    p = doc.add_paragraph()
    p.paragraph_format.left_indent = Cm(0.74)
    p.paragraph_format.right_indent = Cm(0.74)
    p.paragraph_format.space_before = Pt(3)
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = 1.15
    r = p.add_run(text)
    set_run_font(r, size=10.5, color="555555", italic=True)
    return p


def add_figure(doc, image_path, caption, width_cm=15.8):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(2)
    p.add_run().add_picture(str(image_path), width=Cm(width_cm))
    c = doc.add_paragraph()
    c.alignment = WD_ALIGN_PARAGRAPH.CENTER
    c.paragraph_format.space_before = Pt(0)
    c.paragraph_format.space_after = Pt(8)
    r = c.add_run(caption)
    set_run_font(r, size=10.5)
    return p


doc = Document()
sec = doc.sections[0]
sec.top_margin = Cm(3.2)
sec.bottom_margin = Cm(2.2)
sec.left_margin = Cm(2.3)
sec.right_margin = Cm(2.3)
sec.header_distance = Cm(1.5)
sec.footer_distance = Cm(1.2)

styles = doc.styles
styles["Normal"].font.name = "宋体"
styles["Normal"]._element.rPr.rFonts.set(qn("w:ascii"), "Times New Roman")
styles["Normal"]._element.rPr.rFonts.set(qn("w:hAnsi"), "Times New Roman")
styles["Normal"]._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
styles["Normal"].font.size = Pt(12)
styles["Normal"].font.color.rgb = RGBColor(0, 0, 0)
styles["Normal"].paragraph_format.line_spacing = 1.5
styles["Normal"].paragraph_format.first_line_indent = Cm(0.74)
styles["Heading 1"].font.size = Pt(14)
styles["Heading 1"].font.bold = True
styles["Heading 2"].font.size = Pt(12)
styles["Heading 2"].font.bold = True
for name in ("Title", "Heading 1", "Heading 2"):
    styles[name].font.color.rgb = RGBColor(0, 0, 0)
    styles[name]._element.rPr.rFonts.set(qn("w:eastAsia"), "黑体")

doc.core_properties.title = "考核报告"
doc.core_properties.subject = "MSPM0 滚珠管道平衡系统"
doc.core_properties.author = "项目组"

# Cover (matches the reference report's centered hierarchy)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
if (ROOT / "template_logo.jpeg").exists():
    p.add_run().add_picture(str(ROOT / "template_logo.jpeg"), width=Cm(3.0))
for _ in range(2):
    doc.add_paragraph().paragraph_format.space_after = Pt(0)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before = Pt(24)
p.paragraph_format.space_after = Pt(8)
r = p.add_run("2026 年滚珠管道平衡系统")
set_run_font(r, name="黑体", size=18, bold=True)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_after = Pt(36)
r = p.add_run("考核报告")
set_run_font(r, name="黑体", size=22, bold=True)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_after = Pt(8)
r = p.add_run("题目：MSPM0G3507 滚珠管道平衡系统")
set_run_font(r, name="黑体", size=15, bold=True)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_after = Pt(8)
r = p.add_run("组别：【本科组】")
set_run_font(r, name="黑体", size=15, bold=True)
for _ in range(5):
    doc.add_paragraph().paragraph_format.space_after = Pt(0)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("2026 年 9 月 18 日")
set_run_font(r, name="黑体", size=15)
doc.add_page_break()

add_heading(doc, "摘要", 1)
add_body(doc, "这套东西干的事说起来不复杂：MSPM0G3507 当大脑，听 K230 告诉它小球在哪、跑多快，算完该把平台翘到哪个角度，扔给步进电机去执行；电机转没转到位置，编码器再盯一眼反馈回来。报告主要讲控制思路怎么想的、硬件怎么接的、几个任务分别怎么跑的，以及目前测下来什么结果。")
add_body(doc, "软件这边四组自动化测试全过了——平衡控制的边界情况、TASK 1 两段定位、TASK 2 多目标序列、TASK 3 正弦跟踪都覆盖到了。说明状态机和异常保护这块底子还算稳，基本能达到题目要求的精度（偶尔发癫就算了）。")

add_heading(doc, "一 项目概况", 1)
add_body(doc, "说白了就是个平衡问题：小球往哪边偏，平台就得往那边翘，翘得要快，但不能太猛。软件上拆成两层干：外环盯着小球位置和速度，决定平台该往哪边倾；内环盯着编码器角度，确认电机真把平台转到了指定位置。普通平衡、TASK 1、TASK 2、TASK 3 走的都是同一条路，区别只在目标轨迹和完成条件。")
add_table(doc, ["模块", "主要职责", "对应文件"], [
    ["视觉检测（K230）", "ROI 裁剪、模型推理、像素标定、卡尔曼跟踪与串口组帧", "K230: main.py / ball_control.py"],
    ["视觉通信", "接收 K230 帧、校验有效性、维护数据时间戳", "user_driver/mspm0_k230_comm.c"],
    ["平衡外环", "位置滤波、速度估计、速度规划、制动和保持", "user_driver/balance_profile.h"],
    ["角度内环", "编码器反馈、目标角度限制、电机频率输出", "user_driver/balance_pid.c"],
    ["任务状态机", "任务启动检查、阶段切换、完成与失败判定", "user_driver/task1.h / task2.h / task3.h"],
    ["验证工具", "编译 ARM 测试并用 Unicorn 执行状态机", "tests/run_*.py"],
], widths=[3.0, 7.6, 5.5])
add_heading(doc, "1.1 硬件原理图与接口说明", 2)
add_body(doc, "看原理图，这块板子布局还算清爽：中间是 MSPM0G3507 主控，右边集中了电源、K230 串口和步进电机接口，下面是 OLED 和按键。这么排的好处是线不打架——电源、通信、执行器各走各的，出问题也好排查：到底是数据没收到、控制算错了，还是电机根本没动。主控这边 3.3 V 逻辑，电机和外部模块走独立电源。")
add_figure(doc, Path(r"C:\Users\Ivan\Desktop\考核原理图.png"), "图 1 滚珠管道平衡系统硬件原理图")
add_table(doc, ["电路模块", "图中接口或网络", "在系统中的作用"], [
    ["MSPM0G3507 主控", "H16、H17、H18、H19", "运行控制算法、任务状态机、串口通信、显示与按键扫描"],
    ["降压模块 U3", "12V 输入、5V、3V3、GND", "将外部输入电源转换为控制板和外设所需电压"],
    ["D36A 模块供电", "P4：+12V、GND", "为 D36A 相关模块提供独立电源"],
    ["控制板供电", "P1、SW5、VCC、+12V、GND", "控制板电源接入与电源开关控制"],
    ["K230 串口", "P3：K230_RX、K230_TX、GND", "接收视觉位置、速度和状态数据"],
    ["步进电机", "P2：GND、ST、DIR、EN；U12", "输出步进脉冲、方向和使能信号，驱动平台调节机构"],
    ["OLED 屏幕 U2", "3V3、GND、PB2/SCL、PB3/SDA", "显示菜单、任务状态和运行结果"],
    ["控制按键", "PB2、PB3、PB4、PB5 相关按键网络", "完成确认、返回及任务操作输入"],
], widths=[3.6, 5.3, 7.2])
add_source_note(doc, "本节接口名称依据提供的原理图网络标号整理；上板前仍应以 PCB 实际走线、连接器丝印和电源实测结果复核。")
add_heading(doc, "1.2 方案取舍", 2)
add_body(doc, "写代码的时候没把所有事往一个大循环里塞，视觉、外环、角度内环、任务状态机各干各的。这么搞最大的好处是每层都能单独看、单独测：视觉帧不对就先查数据，位置控制不用被 OLED 刷新拖着走，视觉临时丢帧的时候电机内环还能自己把安全收尾做完。代价就是模块之间的时间戳、单位、边界条件得提前说死，不然容易打架——这也是为什么报告里把接口和保护逻辑单独拎出来讲。")

add_heading(doc, "二 系统结构与控制流程", 1)
add_body(doc, "每次控制循环干的事一句话就能说完：先听 K230 说小球在哪，再决定平台怎么动。位置和速度拿来后先滤掉抖动，再看离目标还有多远给个参考速度；要是觉得再冲下去刹不住，就提前收油制动。最后编码器内环把目标角度翻译成方向和脉冲频率，平台倾角一变又反过来影响小球，就这么一圈一圈转下去。")
add_figure(doc, ROOT / "flowchart_control.png", "图 2 滚珠管道平衡系统控制流程图")
add_body(doc, "流程图里最关键的一条分支是数据保护：视觉帧无效或者超时了，先停电机，等下一帧有效数据再说，绝不拿旧数据硬推。这么做确实牺牲了一点连续性，但总比通信一抽风平台就瞎动强。")
add_table(doc, ["环节", "输入", "处理", "输出"], [
    ["视觉输入", "位置、速度、时间戳、置信度", "帧校验与有效性判断", "最新有效视觉状态"],
    ["外环估计", "位置与相邻有效帧时间", "一阶位置滤波、速度估计与速度滤波", "x_f、v"],
    ["轨迹规划", "目标位置与当前位置", "速度包络、加速度约束、提前制动", "v_ref、braking"],
    ["平衡控制", "位置误差、速度误差、积分状态", "P、I、速度反馈和输出限幅", "平台目标角度"],
    ["角度内环", "目标角度、编码器角度", "死区、滞回、分段频率控制", "DIR 与 STEP 频率"],
], widths=[2.7, 3.6, 6.2, 3.6])

add_heading(doc, "三 视觉检测与跟踪（K230 端）", 1)
add_body(doc, "K230 那边干的活比“报个坐标”多不少：摄像头画面先裁出管道那一条，送进一个小模型找球；找到后把像素坐标换算成杆上的物理位置，再经卡尔曼滤波把位置、速度、加速度一起估出来，最后打包通过串口发给 MSPM0。这一章把视觉端的处理链路讲清楚，主控端的控制算法从第四章开始。")

add_heading(doc, "3.1 小球检测", 2)
add_body(doc, "摄像头出 640×480 的画面，球只在管道那一条区域里跑，所以用 AI2D 硬件把 ROI（横向几乎铺满、纵向只取管道附近 128 像素高的一条）裁出来，缩放到 320×96 喂给 kmodel，省算力也省时间。模型输出 2550 个候选框，后处理按置信度从高到低挑，门槛 0.30，再卡一下宽高比和尺寸，把明显不是球的框扔掉。最高分要是个误检也不会直接放弃，而是继续往下看下一个候选，避免真球被一个坏框挡住。检测框中心还要投影到杆轴上，偏离杆轴太远或位置超出杆长范围的一律判误检。")
add_table(doc, ["检测参数", "取值", "说明"], [
    ["摄像头分辨率", "640×480", "显示通道与 AI 通道同尺寸，共用一套坐标系"],
    ["ROI 区域", "x=3, y=154, 630×128", "AI2D 硬件裁剪，只保留管道所在条带"],
    ["模型输入", "320×96", "ROI 缩放后送入 kmodel"],
    ["置信度阈值", "0.30", "低于此值的候选框直接丢弃"],
    ["框体尺寸/宽高比", "5~100 px、5~120 px、0.4~2.5", "过滤形状明显不对的误检框"],
    ["实测帧率", "约 52 FPS", "约 19.2 ms 一帧"],
], widths=[3.6, 4.4, 8.3])

add_heading(doc, "3.2 像素到杆上位置的标定", 2)
add_body(doc, "检测框中心是像素坐标，得换算成杆上的厘米数。标定时在杆上取三个点：负端 (15, 250) 对应 -12.5 cm，零点 (320, 250)，正端 (620, 250) 对应 +12.5 cm，整根有效杆长 25 cm。检测到的像素点先投影到杆轴这条直线上，垂直距离超过 55 像素的判为误检，投影位置超出 ±12.5 cm 也不要。映射以零点为界分两段线性插值，比一根直线拉通能减小透视误差。正方向还额外实测了一张 10 点校准表，把几何映射的读数逐段修正到真实位置；负方向暂时用单位比例，等补测数据再细化。")

add_heading(doc, "3.3 卡尔曼跟踪与丢帧处理", 2)
add_body(doc, "原始检测一帧一跳，直接拿去控制会抖。K230 端跑了一个三状态（位置、速度、加速度）的常加速度卡尔曼滤波器。帧间隔 dt 取实测值和标称 19.2 ms 的加权混合（实测权重 0.85），把帧率抖动压下去。速度和加速度分别限在 ±35 cm/s 和 ±80 cm/s²，防止一个坏测量算出离谱的运动状态。滤波器另外做了三层保护：")
add_bullet(doc, "新息门控：测量值离预测位置太远（门限为 1 cm 再加速度外推量）就拒绝这一帧；但如果新位置连续 3 帧都对得上，认为球确实跳到了新位置，重新捕获，不会把真位移一直挡在门外。")
add_bullet(doc, "短时丢帧 coast：检测器偶尔丢一两帧时，滤波器靠预测继续输出，最多撑 3 帧；coast 期间速度乘 0.75、加速度乘 0.50 逐帧衰减，输出位置还限制在最后一次测量值 ±2 cm 以内，不会越飘越远。")
add_bullet(doc, "预测超前：有新测量时，输出位置额外做 2 帧超前预测（超前量限 ±3 cm），给控制端争取一点反应时间；coast 期间不做超前。")
add_body(doc, "连续丢帧超过 3 帧还没捡回来，滤波器直接复位、输出“丢失”，主控端收到后停机等待。")

add_heading(doc, "3.4 串口数据协议", 2)
add_body(doc, "K230 和 MSPM0 之间走 UART1，115200 波特率（TX=GPIO9、RX=GPIO10）。每帧固定 18 字节，小端序，末尾带 CRC16-CCITT 校验，格式如下：")
add_table(doc, ["字节偏移", "字段", "长度", "说明"], [
    ["0~1", "帧头", "2", "固定 0xA5 0x5A"],
    ["2", "协议版本", "1", "当前为 1"],
    ["3", "负载长度", "1", "固定 12"],
    ["4~5", "序列号", "2", "u16，逐帧递增，用于识别重复帧与丢包"],
    ["6~9", "时间戳", "4", "u32，单位 ms，主控据此判断数据是否超时"],
    ["10~11", "位置 x", "2", "int16，单位 mm"],
    ["12~13", "速度 vx", "2", "int16，单位 mm/s"],
    ["14", "置信度", "1", "0~100"],
    ["15", "状态位", "1", "见下方说明"],
    ["16~17", "CRC16", "2", "CCITT，多项式 0x1021，初值 0xFFFF"],
], widths=[2.2, 2.6, 1.6, 9.9])
add_body(doc, "状态位里：0x02 表示位置有效，0x05 表示本帧确实拿到了新测量，0x10 表示当前输出靠预测维持（正在 coast，或测量被门控拒绝），0x20 表示球已丢失。主控端收到后会校验帧头、版本、负载长度和 CRC，任何一项不对就丢包；状态里带“预测/保持”标志的帧也不会被当成真实测量，只会用来维持显示和安全收尾。")

add_heading(doc, "四 核心算法与计算公式", 1)
add_source_note(doc, "说明：本报告中的计算公式按 LaTeX 语义整理，并在页面中采用可直接阅读的数学排版显示。")
add_heading(doc, "4.1 位置与速度估计", 2)
add_body(doc, "视觉数据最怕的是每帧之间数据在那抖，完全没数据反而少见。所以位置先过一阶低通，速度也拿相邻有效帧估出来再滤一道。只有真收到新帧才推进外环，重复帧直接跳过，不会拿旧数据当新运动去攒积分或算微分。")
add_formula(doc, r"$x_f(k) = x_f(k-1) + 0.45\left[x(k)-x_f(k-1)\right]$", "位置一阶低通滤波")
add_formula(doc, r"$v_{raw}(k) = \frac{x_f(k)-x_f(k-1)}{\Delta t}$", "相邻有效帧速度估计")
add_formula(doc, r"$v(k) = v(k-1) + 0.25\left[v_{raw}(k)-v(k-1)\right]$", "速度低通滤波")

add_heading(doc, "4.2 距离—速度规划与提前制动", 2)
add_body(doc, "离目标远就让它快跑，快到了就提前收力。所以速度上限写不死，跟着剩余距离往下压。制动这块还设了进入和退出两个阈值，防止小球在目标附近来回蹭、一会制动一会松。")
add_formula(doc, r"$e = x_t - x_f$", "位置误差")
add_formula(doc, r"$d = \max\left(|e|-2\,\mathrm{mm},0\right)$", "扣除目标附近的速度规划带")
add_formula(doc, r"$v_{allow}=\min\left(40\,\mathrm{mm/s},\sqrt{2\cdot100\,\mathrm{mm/s^2}\cdot d}\right)$", "速度包络")
add_formula(doc, r"$d_{stop}=\frac{v_{toward}^{2}}{2\cdot100}$", "理论停止距离")
add_formula(doc, r"$braking=1\quad\mathrm{if}\quad d_{stop}\ge0.85|e|$", "进入制动；当剩余距离满足退出阈值时解除")

add_heading(doc, "4.3 平衡控制输出", 2)
add_body(doc, "控制器就盯三件事：还差多远、速度方向对不对、有没有一直偏那么一点。P 项把小球往回拉，速度反馈提前刹车，积分只在范围内慢慢补。算出来的角度还要卡上下限、限变化率，保证电机拿到的是连续可执行的指令，不会突然给个跳变让它抽风。")
add_formula(doc, r"$u = 1.5\left[K_p e + K_v(v_{ref}-v)+I\right]$", "外环控制输出")
add_formula(doc, r"$I(k)=\operatorname{clip}\left(I(k-1)+K_i e, I_{min}, I_{max}\right)$", "受限积分，仅在允许的误差与速度范围内累积")
add_formula(doc, r"$\theta_{target}=\operatorname{clip}\left(39.2^\circ-u,9.2^\circ,69.2^\circ\right)$", "平台目标角度；机械零点为 39.2°，相对限幅为 ±30°")
add_formula(doc, r"|e|\le2\,\mathrm{mm}\ \land\ |v|\le5\,\mathrm{mm/s}$", "进入保持区的条件")
add_body(doc, "机械零点设的是 39.2°。进了保持状态就慢慢回到这个角度附近；位置误差超 4 mm 或者速度超 12 mm/s 就退出保持。普通模式初始参数 Kp=0.10、Ki=0.035、Kv=0.07，实际跑的时候以 *_used 通道为准。")

add_heading(doc, "4.4 TASK 3 正弦跟踪", 2)
add_body(doc, "TASK 3 考的是跟着走的能力，比的不是一次到不到位。目标位置按 4 秒周期、80 mm 幅值来回变，控制器同时看位置、速度和加速度，提前给后面要发生的运动留点余量；当然角度和变化率还是限着的，不能为了追曲线把平台搞得太猛。")
add_formula(doc, r"$x_{ref}(t)=80\sin\left(\frac{2\pi}{4}t\right)\ \mathrm{mm}$", "TASK 3 位置参考")
add_formula(doc, r"$v_{ref}(t)=80\frac{2\pi}{4}\cos\left(\frac{2\pi}{4}t\right)\ \mathrm{mm/s}$", "TASK 3 速度参考")
add_formula(doc, r"$a_{ref}(t)=-\left(\frac{2\pi}{4}\right)^2x_{ref}(t)$", "TASK 3 加速度参考")
add_formula(doc, r"$u_{raw}=1.5\left[K_p(x_{ref}-x_f)+K_v(v_{ref}-v_f)+K_a a_{ref}\right]$", "TASK 3 控制量")

add_heading(doc, "五 功能实现与考核指标", 1)
add_table(doc, ["模式", "目标与过程", "主要判定", "结果"], [
    ["普通平衡", "视觉跟踪目标位置，保持小球在目标附近", "位置误差、速度、保持滞回", "已实现"],
    ["TASK 1", "0 → +60 mm → -60 mm，两段平滑过渡", "两端分别连续稳定 4 s，支持无效数据与重启", "自动化测试通过"],
    ["TASK 2", "O → +60 mm → -50 mm → O，三段目标序列", "每个目标连续停留 500 ms，检查 ±10 mm、±10 mm/s、边界与超时", "自动化测试通过"],
    ["TASK 3", "连续跟踪 ±80 mm、4 s 周期正弦轨迹", "速度跟踪、变化率限制、误差统计、丢帧与重启", "自动化测试通过"],
], widths=[2.3, 5.2, 6.0, 2.6])
add_body(doc, "做工程最烦的不是某次误差大，而是数据异常了系统还在那“自信地跑”。所以数据超时就停机，重复帧不推进任务计时，视觉恢复后先从当前电机角度重新接上，任务完了或挂了就停序列、回到 39.2° 机械零点。")

add_heading(doc, "六 自动化验证结果", 1)
add_body(doc, "搞自动化测试不是为了拿仿真结果冒充实物成绩，而是先把软件里最容易踩的坑挨个过一遍。测试脚本用 TI ARM LLVM 编译器编出 ARM Thumb 程序，再用 Unicorn 跑状态机，重点盯边界情况、无效数据、重启和时钟回绕。下面这些是报告生成时在工程目录里实际跑出来的结果。")
add_table(doc, ["测试项", "执行命令", "验证范围", "结果"], [
    ["平衡控制边界", "python tests/run_balance_profile_test.py", "对称性、速度包络、提前制动、保持、积分限幅、变化率、复位、时钟回绕", "PASS"],
    ["TASK 1", "python tests/run_task1_test.py", "斜坡、边界、连续 4 s、无效/过期数据、重启、时钟回绕", "PASS"],
    ["TASK 2", "python tests/run_task2_test.py", "目标序列、边界、速度、连续停留、超时、越界、重启、回绕", "PASS"],
    ["TASK 3", "python tests/run_task3_test.py", "正弦周期、速度跟踪、变化率、误差统计、丢帧、重启、回绕", "PASS"],
], widths=[2.8, 5.2, 5.5, 2.6])
add_body(doc, "四项测试的共同思路是：正常能跑完，出问题也能安全停住——无效数据、超时、越界、重启、时钟回绕，挨个喂进去看反应。目前全 PASS，说明这套软件逻辑扛得住这组回归检查。")
add_source_note(doc, "自动化测试通过说明软件状态机满足测试用例，不等同于整机机械系统已经完成闭环验收。")

add_heading(doc, "七 工程质量与风险", 1)
add_heading(doc, "7.1 已完成事项", 2)
for item in [
    "K230 端跑通了 ROI 检测、像素—杆位标定、卡尔曼跟踪和 18 字节 CRC 串口协议。",
    "视觉数据有效性、超时和重复帧处理写好了，控制器只认新的有效数据。",
    "距离—速度规划和提前制动做完了，制动加了滞回，不在目标附近来回切。",
    "TASK 1、TASK 2 的阶段状态机和 TASK 3 的连续正弦跟踪控制都跑通了。",
    "编码器角度内环、目标角度限幅、变化率限制和电机停止保护都加上了。",
    "搭了 ARM 仿真自动化测试，异常数据、重启、SysTick 回绕这些边界场景都覆盖到了。",
]:
    add_bullet(doc, item)
add_heading(doc, "7.2 仍需实物验证的项目", 2)
for item in [
    "实际的小球、管道、传动比和电机参数拿到手后，速度规划和制动距离得重新校准。",
    "相机处理、串口传输、控制周期和电机响应的总延迟，得拿实物量出来。",
    "正负方向分别采小角度段的球加速度和平台角度斜率，用来定加速度前馈 Ka。",
    "完整跑一遍日志，启动、到达、过冲、保持、停止都录下来，再照着调参。",
]:
    add_bullet(doc, item)

add_heading(doc, "八 结论", 1)
add_body(doc, "到现在，“看见小球 → 算出动作 → 驱动平台 → 再看下一帧”这条链已经跑通了，普通平衡、两段定位、多目标序列、连续正弦跟踪都有对应实现。自动化测试全过，状态机和保护逻辑经得起反复查。接下来不用再堆新功能了，得回实物平台上把延迟、机械间隙和制动距离老老实实测清楚，再拿这些数据把参数调稳。")

add_heading(doc, "附录 A 主要文件索引", 1)
add_table(doc, ["路径", "用途"], [
    ["K230: main.py", "摄像头采集、AI2D ROI 裁剪、kmodel 推理、检测后处理与显示"],
    ["K230: ball_control.py", "像素—杆位标定、三状态卡尔曼跟踪、18 字节串口组帧与 CRC"],
    ["user_driver/mspm0_k230_comm.c", "MSPM0 端串口接收、帧校验与视觉状态解析"],
    ["user_driver/balance_profile.h", "位置滤波、速度估计、速度规划、制动、保持与外环参数"],
    ["user_driver/balance_pid.c", "平台角度控制、编码器反馈、步进电机输出"],
    ["user_driver/task1.h", "TASK 1 任务流程与阶段判定"],
    ["user_driver/task2.h", "TASK 2 目标序列与结果判定"],
    ["user_driver/task3.h", "TASK 3 正弦参考与连续跟踪控制"],
    ["tests/run_balance_profile_test.py", "平衡控制边界自动化测试入口"],
    ["tests/run_task1_test.py / run_task2_test.py / run_task3_test.py", "三项任务自动化测试入口"],
], widths=[5.5, 10.6])

footer = sec.footer.paragraphs[0]
add_page_number(footer)

doc.save(OUTPUT)
print(OUTPUT)
