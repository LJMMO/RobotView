# -*- coding: utf-8 -*-
"""初版毕业论文：铸件典型工艺特征识别与机器人打磨轨迹生成。"""
from pathlib import Path

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING
from docx.oxml import parse_xml
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

OUT = Path(r"E:\Robot\论文\铸件典型工艺特征识别与机器人打磨轨迹生成_初稿.docx")


def esc(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def r(text: str, plain: bool = False) -> str:
    style = '<m:rPr><m:sty m:val="p"/></m:rPr>' if plain else ""
    return f'<m:r>{style}<m:t xml:space="preserve">{esc(text)}</m:t></m:r>'


def sub(base: str, lower: str) -> str:
    return f"<m:sSub><m:e>{base}</m:e><m:sub>{lower}</m:sub></m:sSub>"


def sup(base: str, upper: str) -> str:
    return f"<m:sSup><m:e>{base}</m:e><m:sup>{upper}</m:sup></m:sSup>"


def frac(num: str, den: str) -> str:
    return f"<m:f><m:num>{num}</m:num><m:den>{den}</m:den></m:f>"


def rad(expr: str) -> str:
    return (
        '<m:rad><m:radPr><m:degHide m:val="1"/></m:radPr>'
        f"<m:deg/><m:e>{expr}</m:e></m:rad>"
    )


def nary(char: str, lower: str, upper: str, expr: str) -> str:
    return (
        f'<m:nary><m:naryPr><m:chr m:val="{char}"/>'
        '<m:limLoc m:val="undOvr"/></m:naryPr>'
        f"<m:sub>{lower}</m:sub><m:sup>{upper}</m:sup><m:e>{expr}</m:e></m:nary>"
    )


def delim(expr: str, left: str = "(", right: str = ")") -> str:
    return (
        f'<m:d><m:dPr><m:begChr m:val="{left}"/><m:endChr m:val="{right}"/></m:dPr>'
        f"<m:e>{expr}</m:e></m:d>"
    )


def set_run_font(run, east="宋体", west="Times New Roman", size=12, bold=False):
    run.bold = bold
    run.font.size = Pt(size)
    run.font.name = west
    run.font.color.rgb = RGBColor(0, 0, 0)
    run._element.rPr.rFonts.set(qn("w:eastAsia"), east)


def shade(cell, color):
    tc = cell._tc
    tc_pr = tc.get_or_add_tcPr()
    tc_pr.append(parse_xml(
        f'<w:shd xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" '
        f'w:fill="{color}"/>'
    ))


def set_borders(table, val="single", sz="4"):
    borders = parse_xml(
        '<w:tblBorders xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main">'
        f'<w:top w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        f'<w:left w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        f'<w:bottom w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        f'<w:right w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        f'<w:insideH w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        f'<w:insideV w:val="{val}" w:sz="{sz}" w:space="0" w:color="000000"/>'
        "</w:tblBorders>"
    )
    table._tbl.tblPr.append(borders)


class Thesis:
    def __init__(self):
        self.doc = Document()
        self.chapter = 0
        self.eq_no = 0
        self.table_no = 0
        self._setup()

    def _setup(self):
        section = self.doc.sections[0]
        section.page_width = Cm(21.0)
        section.page_height = Cm(29.7)
        section.left_margin = Cm(2.8)
        section.right_margin = Cm(2.5)
        section.top_margin = Cm(2.6)
        section.bottom_margin = Cm(2.6)
        section.header_distance = Cm(1.4)
        section.footer_distance = Cm(1.4)
        header = section.header.paragraphs[0]
        header.alignment = WD_ALIGN_PARAGRAPH.CENTER
        run = header.add_run("铸件典型工艺特征识别与机器人打磨轨迹生成")
        set_run_font(run, east="宋体", size=9)
        footer = section.footer.paragraphs[0]
        footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
        self._add_page_field(footer)

        normal = self.doc.styles["Normal"]
        normal.font.name = "Times New Roman"
        normal.font.size = Pt(12)
        normal.element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
        normal.paragraph_format.line_spacing = 1.5
        normal.paragraph_format.space_after = Pt(0)
        normal.paragraph_format.space_before = Pt(0)

    def _add_page_field(self, paragraph):
        run1 = paragraph.add_run()
        run1._r.append(parse_xml(
            '<w:fldChar xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" w:fldCharType="begin"/>'
        ))
        run2 = paragraph.add_run()
        run2._r.append(parse_xml(
            '<w:instrText xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" xml:space="preserve"> PAGE </w:instrText>'
        ))
        run3 = paragraph.add_run()
        run3._r.append(parse_xml(
            '<w:fldChar xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" w:fldCharType="end"/>'
        ))

    def page_break(self):
        self.doc.add_page_break()

    def center(self, text, east="黑体", size=16, bold=True, space_before=0, space_after=6):
        p = self.doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(space_before)
        p.paragraph_format.space_after = Pt(space_after)
        p.paragraph_format.line_spacing = 1.5
        run = p.add_run(text)
        set_run_font(run, east=east, size=size, bold=bold)
        return p

    def body(self, text, indent=True, size=12):
        p = self.doc.add_paragraph()
        p.paragraph_format.line_spacing = 1.5
        p.paragraph_format.first_line_indent = Cm(0.74) if indent else Cm(0)
        p.paragraph_format.space_after = Pt(0)
        run = p.add_run(text)
        set_run_font(run, size=size)
        return p

    def h1(self, text):
        self.chapter += 1
        self.eq_no = 0
        self.table_no = 0
        p = self.doc.add_paragraph()
        p.style = self.doc.styles["Heading 1"]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(18)
        p.paragraph_format.space_after = Pt(12)
        p.paragraph_format.line_spacing = 1.5
        run = p.add_run(text)
        set_run_font(run, east="黑体", size=16, bold=True)
        return p

    def h2(self, text):
        p = self.doc.add_paragraph()
        p.style = self.doc.styles["Heading 2"]
        p.paragraph_format.space_before = Pt(12)
        p.paragraph_format.space_after = Pt(6)
        p.paragraph_format.line_spacing = 1.5
        run = p.add_run(text)
        set_run_font(run, east="黑体", size=14, bold=True)
        return p

    def h3(self, text):
        p = self.doc.add_paragraph()
        p.style = self.doc.styles["Heading 3"]
        p.paragraph_format.space_before = Pt(8)
        p.paragraph_format.space_after = Pt(4)
        p.paragraph_format.line_spacing = 1.5
        run = p.add_run(text)
        set_run_font(run, east="黑体", size=12, bold=True)
        return p

    def caption(self, text):
        p = self.doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(6)
        p.paragraph_format.space_after = Pt(8)
        run = p.add_run(text)
        set_run_font(run, east="宋体", size=10.5, bold=True)
        return p

    def eq(self, inner: str):
        self.eq_no += 1
        label = f"（{self.chapter}-{self.eq_no}）"
        table = self.doc.add_table(rows=1, cols=3)
        table.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_borders(table, val="nil", sz="0")
        widths = (Cm(1.3), Cm(12.0), Cm(2.4))
        for cell, width in zip(table.rows[0].cells, widths):
            cell.width = width
        mid = table.cell(0, 1).paragraphs[0]
        mid.alignment = WD_ALIGN_PARAGRAPH.CENTER
        mid.paragraph_format.space_before = Pt(3)
        mid.paragraph_format.space_after = Pt(3)
        mid._p.append(parse_xml(
            '<m:oMath xmlns:m="http://schemas.openxmlformats.org/officeDocument/2006/math">'
            f"{inner}</m:oMath>"
        ))
        right = table.cell(0, 2).paragraphs[0]
        right.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        run = right.add_run(label)
        set_run_font(run, size=12)
        return label

    def table(self, headers, rows, caption):
        self.table_no += 1
        self.caption(f"表{self.chapter}-{self.table_no}  {caption}")
        table = self.doc.add_table(rows=1 + len(rows), cols=len(headers))
        table.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_borders(table)
        for index, header in enumerate(headers):
            cell = table.rows[0].cells[index]
            cell.text = ""
            p = cell.paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            run = p.add_run(header)
            set_run_font(run, east="黑体", size=10.5, bold=True)
            shade(cell, "D9E2F3")
        for row_index, row in enumerate(rows):
            for col_index, value in enumerate(row):
                cell = table.rows[row_index + 1].cells[col_index]
                cell.text = ""
                p = cell.paragraphs[0]
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                run = p.add_run(str(value))
                set_run_font(run, size=10.5)
        return table

    def bullets(self, items):
        for item in items:
            p = self.doc.add_paragraph()
            p.paragraph_format.left_indent = Cm(0.74)
            p.paragraph_format.first_line_indent = Cm(0)
            p.paragraph_format.line_spacing = 1.5
            run = p.add_run("（" + item[0] + "）" + item[1:] if False else item)
            set_run_font(run, size=12)

    def toc(self):
        p = self.doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.LEFT
        begin = p.add_run()
        begin._r.append(parse_xml(
            '<w:fldChar xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" w:fldCharType="begin"/>'
        ))
        instr = p.add_run()
        instr._r.append(parse_xml(
            '<w:instrText xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" xml:space="preserve"> TOC \\o "1-2" \\h \\z \\u </w:instrText>'
        ))
        separate = p.add_run()
        separate._r.append(parse_xml(
            '<w:fldChar xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" w:fldCharType="separate"/>'
        ))
        hint = p.add_run("打开文档后，在目录处右键并选择“更新域”，即可生成页码。")
        set_run_font(hint, size=12)
        end = p.add_run()
        end._r.append(parse_xml(
            '<w:fldChar xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" w:fldCharType="end"/>'
        ))


def build():
    t = Thesis()
    cover(t)
    abstract(t)
    t.page_break()
    t.center("目  录", size=16)
    t.body("目录域已写入。用 Word 打开后右键更新域，即可按标题生成带页码的目录。", indent=False)
    t.toc()
    chapter1(t)
    chapter2(t)
    chapter3(t)
    chapter4(t)
    chapter5(t)
    chapter6(t)
    chapter7(t)
    chapter8(t)
    references(t)
    appendix(t)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    t.doc.save(str(OUT))
    print(OUT)


def cover(t: Thesis):
    t.center("本科 / 硕士学位论文", size=18, space_before=24, space_after=18)
    t.center("（初稿）", size=14, bold=False, space_after=24)
    t.center("铸件典型工艺特征识别与", size=22, space_before=12, space_after=0)
    t.center("机器人打磨轨迹生成", size=22, space_after=24)
    rows = [
        "学    校：____________________",
        "学    院：____________________",
        "专    业：____________________",
        "学生姓名：____________________",
        "指导教师：____________________",
        "完成日期：2026 年",
    ]
    for line in rows:
        t.center(line, east="宋体", size=14, bold=False, space_before=6, space_after=6)
    t.page_break()
    t.center("初稿说明", size=16)
    t.body("本稿根据已实现的铸件打磨软件整理，技术路线、公式和默认参数与当前程序一致。程序采用 C++17，界面为 Qt，视觉推理使用 ONNX Runtime 与 OpenCV，点云使用 PCL 与 Eigen，曲面与实体使用 Open CASCADE，场景显示使用 OpenSceneGraph。")
    t.body("识别、反投影、二次曲面拟合、参数面离散、等测地线离散、刀轴建立和进退刀均已在程序中实现。第7章只给出评价指标、实验步骤和空白记录表。未经同一数据集实测的精度、召回率和轨迹偏差不写入正文，以免把未完成的实验写成已有结果。")
    t.body("学校、学院、专业、姓名和指导教师留空，定稿前替换。参考文献只列出本文方法直接依据的公开文献。")


def abstract(t: Thesis):
    t.page_break()
    t.center("摘  要", size=16)
    t.body("铸件清整打磨的对象多为浇冒口残留、飞边、分型面凸起和局部凹坑。这些特征形状不规则，人工示教效率低，而且同一批铸件的位置和余量并不完全一致。本文给出一条从图像到机器人刀路的技术路线：先用实例分割识别典型工艺特征，再把分割区域反投影成点云并拟合曲面，最后在曲面上生成带刀轴的打磨轨迹。")
    t.body("特征识别采用 YOLOv8 分割网络。彩色图按比例缩放后用灰色边框补齐到网络输入尺寸，推理得到边界框、类别得分和 32 维掩膜系数。掩膜由系数与原型图线性组合后再经 Sigmoid 和 0.5 阈值得到。与彩色图像素对齐的深度图在掩膜内按针孔模型反投影，特征点记为红色，背景点记为绿色。可选体素下采样用于控制点数。")
    t.body("曲面拟合不直接使用带噪声的特征点，而是在特征周围半径内提取铸件本体点。本体点的协方差矩阵最小特征值对应的特征向量取为局部法向，由此建立切平面坐标。在该坐标下用六参数二次多项式描述高度，正规方程由 6×6 矩阵的 LDLT 分解求解，并用残差均方根评价拟合质量。特征点在切平面上的包络向外扩张一个搜索半径后，按步长生成三角网格。特征与邻域本体的深度中位数之差用来区分凸起和凹坑。")
    t.body("轨迹在加工曲面上采样。单张参数面按参数域弓字走刀，法向取两偏导的叉积。多张连续曲面先建立共同的主轴标架，再把网格点投影回各张曲面。等测地线方法以网格外边界为源，用 Dijkstra 计算曲面距离，按间距提取等值线，使刀路间距沿曲面而不是沿参数均匀。刀位点的切向、副法向和法向组成工具坐标系，姿态用 ZYX 欧拉角表示。进刀和退刀沿工具轴平移，或在工具轴决定的平面内走圆弧。模型被移动后，使用场景中当前的形状到世界矩阵，避免轨迹仍落在初始位姿。")
    t.body("上述环节已经接到同一套机器人离线编程软件中，可预览刀路并写入打磨程序。定量实验仍需在统一的铸件图像、深度和工艺面上完成，本稿给出指标定义和记录表。")
    p = t.body("关键词：铸件打磨；实例分割；深度反投影；二次曲面拟合；等测地线；机器人轨迹", indent=False)
    p.paragraph_format.space_before = Pt(12)
    t.page_break()
    t.center("Abstract", east="Times New Roman", size=16)
    t.body("Residual gates, flash, parting-line protrusions and local pits on castings are irregular. Teaching a robot for each of them is slow, and the stock varies from piece to piece. This thesis follows a route from images to a grinding path: instance segmentation finds the process feature, the masked depth is back-projected and fitted by a surface, and a tool path with an axis is sampled on that surface.")
    t.body("Recognition uses a YOLOv8 segmentation network. The color image is letterboxed, and the network returns boxes, class scores and 32 mask coefficients. A mask is the sigmoid of the coefficients times the prototype tensor, thresholded at 0.5. Depth pixels aligned with the color image are back-projected by the pinhole model. Feature points are stored separately from the background. A quadratic patch is fitted to body points around the feature in a PCA frame, and the residual RMS measures the fit. Relative height is the difference of depth medians, so a protrusion and a pit are not treated the same way.")
    t.body("Paths are sampled either as a zigzag in parameter space or as geodesic isolines. The geodesic field is a Dijkstra distance on the face mesh from one outer boundary, so the step is a surface distance and can cross a shared edge of connected faces. The tool frame is built from the path tangent and the surface normal, and the pose is stored as a ZYX Euler triple. Approach and retract moves follow the tool axis. If the operator moves the model, the live shape-to-world matrix is used. Quantitative trials are specified but not filled with unmeasured numbers.")
    t.body("Key words: casting grinding; instance segmentation; depth back-projection; quadratic surface fitting; geodesic isoline; robot trajectory", indent=False)


def chapter1(t: Thesis):
    t.page_break()
    t.h1("第1章  绪论")
    t.h2("1.1  研究背景")
    t.body("砂型铸造和精密铸造在凝固、清理之后，表面仍会留下浇口残留、冒口残留、飞边、分型线凸起以及局部凹坑。这些部位尺寸不大，但分布在曲面或棱边上，打磨时既要去掉多余材料，又不能伤及已合格的本体。目前不少车间仍靠工人手持砂轮完成，劳动强度大，粉尘和噪声集中，轨迹一致性也依赖个人经验。")
    t.body("把该工序交给工业机器人，首先要知道特征在哪里，其次要知道该处曲面的形状和法向，最后要把刀位点连成机器人能够执行的位姿序列。铸件个体之间存在错箱、变形和余量波动，只靠名义 CAD 示教不能覆盖全部工件。视觉提供当前工件上的特征位置，曲面拟合把离散点变成可采样的几何，轨迹生成再补上刀轴、进刀和退刀。这三步构成本文的技术路线。")
    t.h2("1.2  国内外研究现状")
    t.h3("1.2.1  工艺特征识别")
    t.body("早期视觉检测多用边缘、阈值和模板匹配，适合对比度稳定的平面特征，难以同时处理多种铸件缺陷和复杂背景。卷积神经网络把分类、定位和分割放到同一前向过程中。YOLO 系列把检测写成单次回归，后续的实例分割头在检测框之外增加掩膜系数，用一组原型图线性组合出像素级区域。对打磨而言，矩形框不够用，砂轮需要落在特征轮廓内部，因此本文采用分割而不是只做目标检测。")
    t.body("二维掩膜还不是加工几何。铸件表面是三维的，同一像素在不同深度上对应不同的空间点。深度相机或结构光传感器提供与彩色图对齐的深度后，才能把掩膜变成点云。点云仍含噪声、空洞和飞点，不能直接当作刀位点。")
    t.h3("1.2.2  曲面重建与刀路")
    t.body("局部曲面常用平面、二次曲面或样条表示。铸件上的飞边和凸台邻域多数可以用切平面上的二次高度场近似，参数少，对本体点的噪声也不像高阶曲面那样敏感。得到曲面之后，刀路有两类取法。一类沿参数域等间隔采样，实现简单，但参数间距不等于曲面弧长。另一类按曲面距离取等值线，刀路间距更接近工艺上的行距。网格上的最短路径可以用 Dijkstra 算法近似测地距离，适合已经三角化的 CAD 面。")
    t.body("机器人执行的不是空间点，而是带姿态的位姿。曲面法向适合作为工具轴，进给方向适合作为工具的另一轴，第三轴由叉积补齐。姿态再写成机器人控制器接受的欧拉角。进刀和退刀如果直接折线切入工件，容易在起终点撞上毛刺，因此要沿工具轴留出安全距离，必要时用圆弧过渡。")
    t.h2("1.3  研究内容与章节安排")
    t.body("本文围绕“识别特征、拟合曲面、生成轨迹”完成以下工作。")
    t.body("（1）建立彩色图与深度图对齐后的识别流程。网络输出经过置信度筛选和非极大值抑制，掩膜映射回原图，再按相机内参反投影为特征点云和背景点云。")
    t.body("（2）在特征邻域提取本体点，估计凸起或凹坑的相对高度，并在主元分析得到的局部标架中拟合二次曲面，输出系数、残差和三角网格。")
    t.body("（3）在加工曲面上生成弓字刀路和等测地线刀路，建立工具坐标系，加入直线或圆弧进退刀，并把位姿变到世界坐标系和机器人基座。")
    t.body("（4）把上述算法接到离线编程软件中，形成从图像、点云到程序预览的操作顺序，并规定后续实验应记录的指标。")
    t.body("全文共八章。第2章给出总体路线和坐标约定。第3章写识别与反投影。第4章写二次曲面拟合和相对高度。第5章写轨迹。第6章写软件模块和数据流。第7章写实验方案。第8章总结并说明尚未完成的实测工作。")


def chapter2(t: Thesis):
    t.page_break()
    t.h1("第2章  总体技术路线")
    t.h2("2.1  问题定义")
    t.body("设工件上存在若干待打磨区域。每个区域需要三样结果：它在图像和三维空间中的范围，它附近本体曲面的几何，以及机器人末端在打磨时应经过的位姿序列。位姿包含位置和姿态。位置决定砂轮接触点附近的刀位点，姿态决定砂轮轴是否沿曲面法向。")
    t.body("输入是一张彩色图、一张与之像素对应的深度图、相机内参，以及可选的 CAD 工艺面。输出是按进刀、加工、退刀排列的位姿。加工段的点位于曲面上，相邻点的间距由行距和步距控制。")
    t.h2("2.2  技术路线")
    t.body("路线分成识别、拟合和轨迹三段，前一段的输出是后一段的输入。识别解决特征在哪里，拟合解决周围表面是什么形状，轨迹解决砂轮按什么顺序、什么姿态走。")
    t.table(
        ["步骤", "输入", "处理", "输出"],
        [
            ["1", "彩色图", "等比缩放并补边，送入分割网络", "框、类别、掩膜"],
            ["2", "掩膜与深度图", "针孔反投影，按掩膜分色", "特征点云、背景点云"],
            ["3", "两类点云", "邻域检索，深度中位数作差", "相对高度，凸起或凹坑"],
            ["4", "特征邻域本体点", "主元标架，二次最小二乘", "曲面系数、RMS、网格"],
            ["5", "拟合曲面或 CAD 面", "弓字采样或等测地线", "带法向的刀位点"],
            ["6", "刀位点", "工具坐标系、进退刀、坐标变换", "机器人位姿程序"],
        ],
        "技术路线及各步输入输出",
    )
    t.body("步骤 4 的网格顶点由二次式算出，法向由偏导算出，因此拟合结果可以直接进入步骤 5。若工艺要求沿 CAD 名义面打磨，视觉只负责确定面和余量，则步骤 5 改为在选定曲面上采样。两种采样共用刀轴和进退刀。")
    t.h2("2.3  坐标系与刚体变换")
    t.body("相机坐标系原点在光心，Z 轴沿光轴指向场景，X 轴向右，Y 轴向下，与图像的列、行方向一致。点云以米为单位。CAD 形状坐标以毫米为单位。机器人程序中的位置用米，转角用度。")
    t.body("刚体位姿写成旋转矩阵与平移。列向量形式的点变换为")
    t.eq(r("p") + r("'") + r(" = ") + r("Rp") + r(" + ") + r("t"))
    t.body("齐次形式为")
    t.eq(
        delim(
            r("p") + r("'") + r(" ; 1"),
            left="[",
            right="]",
        )
        + r(" = ")
        + delim(
            r("R") + r("  ") + r("t") + r(" ;  0") + r("  1"),
            left="[",
            right="]",
        )
        + delim(r("p") + r(" ; 1"), left="[", right="]")
    )
    t.body("其中 R 为 3×3 正交矩阵，t 为平移。场景里的铸件可以被拖动。轨迹不使用导入时的初始位姿，而使用当前形状节点到世界的矩阵，再把毫米换算成米。这样模型移动后，刀路仍贴在模型上。")
    t.body("工具坐标系的三轴在刀位点处定义。进给切向记为 x，曲面法向记为 z，y 由 z 与 x 的叉积得到，并再次叉积使三轴正交。位姿的旋转矩阵以这三个轴为列。")


from thesis_rest import (  # noqa: E402
    appendix,
    chapter3,
    chapter4,
    chapter5,
    chapter6,
    chapter7,
    chapter8,
    references,
)


if __name__ == "__main__":
    build()
