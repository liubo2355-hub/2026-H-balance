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
OUTPUT = Path(r"C:\Users\Ivan\Desktop\考核报告_模板格式版.docx")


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
add_body(doc, "这份报告记录的不是一组孤立的参数，而是一套从视觉数据到电机动作的完整控制链路。系统以 MSPM0G3507 为主控，接收 K230 提供的小球位置和速度信息，再把计算出的平台角度指令交给步进电机执行；编码器反馈则负责把实际角度拉回目标。报告重点说明控制思路、硬件接口、任务模式和验证结果。")
add_body(doc, "目前软件侧的四组自动化测试已经全部通过，覆盖平衡控制边界、TASK 1 两段定位、TASK 2 多目标序列以及 TASK 3 正弦跟踪。这个结果说明状态机和异常保护已经有了比较扎实的基础，但它还不能替代真实平台测试。小球、管道、传动间隙、相机延迟和电机响应，最终都要在上板运行时再确认。")

add_heading(doc, "一 项目概况", 1)
add_body(doc, "项目的核心问题很直观：小球偏到哪边，平台就要向哪边做出足够快、但不能过猛的调整。软件把这个问题拆成两层处理：外环看小球的位置和速度，决定平台应该倾向哪一侧；内环看编码器角度，确保电机真的把平台转到指定位置。普通平衡、TASK 1、TASK 2 和 TASK 3 共用这条主链路，只在目标轨迹和完成条件上有所不同。")
add_table(doc, ["模块", "主要职责", "对应文件"], [
    ["视觉通信", "接收 K230 帧、校验有效性、维护数据时间戳", "user_driver/mspm0_k230_comm.c"],
    ["平衡外环", "位置滤波、速度估计、速度规划、制动和保持", "user_driver/balance_profile.h"],
    ["角度内环", "编码器反馈、目标角度限制、电机频率输出", "user_driver/balance_pid.c"],
    ["任务状态机", "任务启动检查、阶段切换、完成与失败判定", "user_driver/task1.h / task2.h / task3.h"],
    ["验证工具", "编译 ARM 测试并用 Unicorn 执行状态机", "tests/run_*.py"],
], widths=[3.0, 7.6, 5.5])
add_heading(doc, "1.1 硬件原理图与接口说明", 2)
add_body(doc, "从原理图可以看出，这块控制板的连接关系比较清楚：中间是 MSPM0G3507 主控，右侧集中放置电源、K230 串口和步进电机接口，下方是 OLED 与按键。这样的布局让电源线、通信线和执行器控制线各自有明确去向，也方便后续排查“是数据没来、控制没算对，还是电机没有执行”的问题。主控侧使用 3.3 V 逻辑，电机和外部模块通过独立电源接口供电。")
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
add_body(doc, "这套方案没有把所有事情都塞进一个大循环里，而是把视觉、外环、角度内环和任务状态机分开。这样做的好处是每一层都能单独看懂、单独测试：视觉帧异常时先处理数据问题，位置控制不必被显示刷新拖慢，电机内环也能在视觉暂时丢帧时继续完成安全收尾。代价是模块之间的时间戳、单位和边界必须约定清楚，这也是本报告把接口和保护逻辑单独列出的原因。")

add_heading(doc, "二 系统结构与控制流程", 1)
add_body(doc, "系统每次控制循环做的事情可以概括成一句话：先听清视觉在说什么，再决定平台要怎么动。K230 提供小球位置和速度，MSPM0 先滤掉抖动，再根据剩余距离给出参考速度；如果判断继续冲下去会刹不住，就提前进入制动。最后，编码器内环把目标角度变成方向和脉冲频率，平台倾角改变后又会反过来影响小球，闭环就这样不断更新。")
add_figure(doc, ROOT / "flowchart_control.png", "图 2 滚珠管道平衡系统控制流程图")
add_body(doc, "流程图中最重要的一条分支是数据保护：只要视觉帧无效或已经超时，系统就先停住电机，等待下一帧有效数据，不会拿旧数据继续把任务往前推。这样做牺牲了一点连续性，却能避免通信异常时平台突然做出不可解释的动作。")
add_table(doc, ["环节", "输入", "处理", "输出"], [
    ["视觉输入", "位置、速度、时间戳、置信度", "帧校验与有效性判断", "最新有效视觉状态"],
    ["外环估计", "位置与相邻有效帧时间", "一阶位置滤波、速度估计与速度滤波", "x_f、v"],
    ["轨迹规划", "目标位置与当前位置", "速度包络、加速度约束、提前制动", "v_ref、braking"],
    ["平衡控制", "位置误差、速度误差、积分状态", "P、I、速度反馈和输出限幅", "平台目标角度"],
    ["角度内环", "目标角度、编码器角度", "死区、滞回、分段频率控制", "DIR 与 STEP 频率"],
], widths=[2.7, 3.6, 6.2, 3.6])

add_heading(doc, "三 核心算法与计算公式", 1)
add_source_note(doc, "说明：本报告中的计算公式按 LaTeX 语义整理，并在页面中采用可直接阅读的数学排版显示。")
add_heading(doc, "3.1 位置与速度估计", 2)
add_body(doc, "视觉数据最容易出现的问题不是“完全没有数据”，而是数据在相邻几帧之间轻微晃动。因此程序先对位置做一阶低通，再用相邻有效帧估计速度并继续滤波。只有真正收到新帧时才推进外环，重复帧不会被当成新的运动，也不会偷偷改变积分或微分结果。")
add_formula(doc, r"$x_f(k) = x_f(k-1) + 0.45\left[x(k)-x_f(k-1)\right]$", "位置一阶低通滤波")
add_formula(doc, r"$v_{raw}(k) = \frac{x_f(k)-x_f(k-1)}{\Delta t}$", "相邻有效帧速度估计")
add_formula(doc, r"$v(k) = v(k-1) + 0.25\left[v_{raw}(k)-v(k-1)\right]$", "速度低通滤波")

add_heading(doc, "3.2 距离—速度规划与提前制动", 2)
add_body(doc, "小球离目标较远时，可以放心让它快一些；已经接近目标时，控制器就要提前收力。速度参考值因此不是一个固定上限，而是随剩余距离逐渐收敛。制动逻辑再配合进入和退出两个阈值，避免小球在目标附近来回触发制动。")
add_formula(doc, r"$e = x_t - x_f$", "位置误差")
add_formula(doc, r"$d = \max\left(|e|-2\,\mathrm{mm},0\right)$", "扣除目标附近的速度规划带")
add_formula(doc, r"$v_{allow}=\min\left(40\,\mathrm{mm/s},\sqrt{2\cdot100\,\mathrm{mm/s^2}\cdot d}\right)$", "速度包络")
add_formula(doc, r"$d_{stop}=\frac{v_{toward}^{2}}{2\cdot100}$", "理论停止距离")
add_formula(doc, r"$braking=1\quad\mathrm{if}\quad d_{stop}\ge0.85|e|$", "进入制动；当剩余距离满足退出阈值时解除")

add_heading(doc, "3.3 平衡控制输出", 2)
add_body(doc, "控制器真正关心的是三件事：位置还差多少、速度方向对不对，以及是否存在持续的小偏差。P 项负责把小球拉回目标，速度反馈负责提前刹车，积分只在合适的范围内慢慢补偿。算出的结果还要经过角度限幅和变化率限制，确保电机收到的是连续、能执行的指令，而不是突然跳变的角度。")
add_formula(doc, r"$u = 1.5\left[K_p e + K_v(v_{ref}-v)+I\right]$", "外环控制输出")
add_formula(doc, r"$I(k)=\operatorname{clip}\left(I(k-1)+K_i e, I_{min}, I_{max}\right)$", "受限积分，仅在允许的误差与速度范围内累积")
add_formula(doc, r"$\theta_{target}=\operatorname{clip}\left(39.2^\circ-u,9.2^\circ,69.2^\circ\right)$", "平台目标角度；机械零点为 39.2°，相对限幅为 ±30°")
add_formula(doc, r"|e|\le2\,\mathrm{mm}\ \land\ |v|\le5\,\mathrm{mm/s}$", "进入保持区的条件")
add_body(doc, "机械零点（机械中性角）设为 39.2°。保持状态进入后，目标角度逐步回到 39.2° 附近；当位置误差达到 4 mm 或速度达到 12 mm/s 时退出保持。普通模式的初始参数为 Kp=0.10、Ki=0.035、Kv=0.07，实际值以运行时 *_used 通道为准。")

add_heading(doc, "3.4 TASK 3 正弦跟踪", 2)
add_body(doc, "TASK 3 更像是在考察系统的“跟随能力”，而不是单次到点能力。目标位置按 4 s 周期、80 mm 幅值连续变化，控制器同时参考位置、速度和加速度，提前为即将到来的运动留出余量；与此同时，目标角度和变化率仍然受到限制，避免为了追踪曲线而把平台动作做得过激。")
add_formula(doc, r"$x_{ref}(t)=80\sin\left(\frac{2\pi}{4}t\right)\ \mathrm{mm}$", "TASK 3 位置参考")
add_formula(doc, r"$v_{ref}(t)=80\frac{2\pi}{4}\cos\left(\frac{2\pi}{4}t\right)\ \mathrm{mm/s}$", "TASK 3 速度参考")
add_formula(doc, r"$a_{ref}(t)=-\left(\frac{2\pi}{4}\right)^2x_{ref}(t)$", "TASK 3 加速度参考")
add_formula(doc, r"$u_{raw}=1.5\left[K_p(x_{ref}-x_f)+K_v(v_{ref}-v_f)+K_a a_{ref}\right]$", "TASK 3 控制量")

add_heading(doc, "四 功能实现与考核指标", 1)
add_table(doc, ["模式", "目标与过程", "主要判定", "结果"], [
    ["普通平衡", "视觉跟踪目标位置，保持小球在目标附近", "位置误差、速度、保持滞回", "已实现"],
    ["TASK 1", "0 → +60 mm → -60 mm，两段平滑过渡", "两端分别连续稳定 4 s，支持无效数据与重启", "自动化测试通过"],
    ["TASK 2", "O → +60 mm → -50 mm → O，三段目标序列", "每个目标连续停留 500 ms，检查 ±10 mm、±10 mm/s、边界与超时", "自动化测试通过"],
    ["TASK 3", "连续跟踪 ±80 mm、4 s 周期正弦轨迹", "速度跟踪、变化率限制、误差统计、丢帧与重启", "自动化测试通过"],
], widths=[2.3, 5.2, 6.0, 2.6])
add_body(doc, "工程上最怕的不是某一次误差偏大，而是异常数据让系统继续“自信地运行”。因此，数据超时会停机，重复帧不会推进任务计时，视觉恢复后会先从实际电机角度重新接上控制，任务结束或失败也会停止序列并回到 39.2° 机械中性角闭环。")

add_heading(doc, "五 自动化验证结果", 1)
add_body(doc, "自动化测试不是为了把仿真结果包装成实物成绩，而是先把软件逻辑中最容易出错的地方逐项排除。测试脚本使用 TI ARM LLVM 编译器生成 ARM Thumb 程序，再由 Unicorn 执行状态机，重点检查边界、无效数据、重启和时钟回绕等情况。以下结果为报告生成时在当前工程目录实际执行的输出。")
add_table(doc, ["测试项", "执行命令", "验证范围", "结果"], [
    ["平衡控制边界", "python tests/run_balance_profile_test.py", "对称性、速度包络、提前制动、保持、积分限幅、变化率、复位、时钟回绕", "PASS"],
    ["TASK 1", "python tests/run_task1_test.py", "斜坡、边界、连续 4 s、无效/过期数据、重启、时钟回绕", "PASS"],
    ["TASK 2", "python tests/run_task2_test.py", "目标序列、边界、速度、连续停留、超时、越界、重启、回绕", "PASS"],
    ["TASK 3", "python tests/run_task3_test.py", "正弦周期、速度跟踪、变化率、误差统计、丢帧、重启、回绕", "PASS"],
], widths=[2.8, 5.2, 5.5, 2.6])
add_body(doc, "四项测试的共同点是都把“正常运行”和“突然出问题”放在了一起检查：既要能按顺序完成目标，也要能在无效数据、超时、越界、重启或时钟回绕时停在安全状态。当前结果均为 PASS，说明软件逻辑已经通过这组可重复的回归检查。")
add_source_note(doc, "自动化测试通过说明软件状态机满足测试用例，不等同于整机机械系统已经完成闭环验收。")

add_heading(doc, "六 工程质量与风险", 1)
add_heading(doc, "6.1 已完成事项", 2)
for item in [
    "完成视觉数据有效性、超时与重复帧处理，控制器只消费新的有效数据。",
    "完成距离—速度规划与提前制动，使用制动滞回减少目标附近反复切换。",
    "完成 TASK 1、TASK 2 的阶段状态机以及 TASK 3 的连续正弦跟踪控制。",
    "完成编码器角度内环、目标角度限幅、变化率限制和电机停止保护。",
    "建立 ARM 仿真自动化测试，覆盖异常数据、重启和 SysTick 回绕等边界场景。",
]:
    add_bullet(doc, item)
add_heading(doc, "6.2 仍需实物验证的项目", 2)
for item in [
    "需要在实际小球、管道、传动比和电机参数下重新确认速度规划和制动距离。",
    "需要测量相机处理、串口传输、控制周期和电机响应造成的总延迟。",
    "需要在正负方向分别采集小角度段的球加速度与平台角度斜率，用于确定加速度前馈 Ka。",
    "需要记录完整运行日志，至少覆盖启动、到达、过冲、保持和停止过程，再做参数迭代。",
]:
    add_bullet(doc, item)

add_heading(doc, "七 结论", 1)
add_body(doc, "到目前为止，项目已经把“看见小球、算出动作、驱动平台、再看下一帧”这条链路跑通了，普通平衡、两段定位、多目标序列和连续正弦跟踪也都有对应实现。自动化测试全部通过，说明软件的状态机和保护逻辑经得起反复检查。下一步不需要再堆更多抽象功能，而是要回到实物平台，认真测清楚延迟、机械间隙和制动距离，再用这些数据把参数调到真正稳定。")

add_heading(doc, "附录 A 主要文件索引", 1)
add_table(doc, ["路径", "用途"], [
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
