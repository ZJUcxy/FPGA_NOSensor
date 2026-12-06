# -*- coding: utf-8 -*-
"""把 docs/*.md 编译成一份 Word 文档（供评审/打印）。

用法：
    python docs/build_docx.py            # 生成 docs/无感控制技术方案_Kintex7.docx
    python docs/build_docx.py --check    # 只做结构自检

约定：脚本只做"够用"的 Markdown 子集渲染——标题、段落、列表、表格、代码块、
图片、引用、水平线；复杂语法不做。源文件仍是 docs/*.md（唯一事实来源）。
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PARTS = [HERE / "01_无感控制技术方案.md", HERE / "02_FPGA实现方案.md"]
OUT = HERE / "无感控制技术方案_Kintex7.docx"

BODY_FONT = "宋体"
BODY_LATIN = "Times New Roman"
HEAD_FONT = "微软雅黑"
CODE_FONT = "Consolas"

RE_HEADING = re.compile(r"^(#{1,6})\s+(.*)$")
RE_IMAGE = re.compile(r"^!\[(.*?)\]\((.*?)\)\s*$")
RE_TABLE_SEP = re.compile(r"^\|?\s*:?-{2,}:?\s*(\|\s*:?-{2,}:?\s*)+\|?\s*$")
RE_OL = re.compile(r"^(\d+)\.\s+(.*)$")
RE_UL = re.compile(r"^[-*]\s+(.*)$")
RE_INLINE = re.compile(r"(\*\*.+?\*\*|`[^`]+`|\*[^*]+\*)")


# --------------------------------------------------------------------------
# 低层排版工具
# --------------------------------------------------------------------------
def set_run_font(run, size=None, bold=None, color=None, font=None, latin=None, italic=None):
    if font:
        run.font.name = latin or font
        run._element.rPr.rFonts.set(qn("w:eastAsia"), font)
    elif latin:
        run.font.name = latin
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = RGBColor(*color)


def shade(cell_or_par, hex_fill: str):
    el = cell_or_par._element if hasattr(cell_or_par, "_element") else cell_or_par
    pr = el.get_or_add_tcPr() if hasattr(el, "get_or_add_tcPr") else el.get_or_add_pPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), hex_fill)
    pr.append(shd)


def add_field(paragraph, instr: str, placeholder: str = ""):
    run = paragraph.add_run()
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    run._r.append(fld_begin)
    run2 = paragraph.add_run()
    instr_el = OxmlElement("w:instrText")
    instr_el.set(qn("xml:space"), "preserve")
    instr_el.text = instr
    run2._r.append(instr_el)
    run3 = paragraph.add_run()
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    run3._r.append(fld_sep)
    if placeholder:
        paragraph.add_run(placeholder)
    run4 = paragraph.add_run()
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    run4._r.append(fld_end)


def add_inline(paragraph, text: str, size=10.5):
    """渲染 **粗体**、`代码`、*斜体*。"""
    for tok in RE_INLINE.split(text):
        if not tok:
            continue
        if tok.startswith("**") and tok.endswith("**") and len(tok) > 4:
            r = paragraph.add_run(tok[2:-2])
            set_run_font(r, size=size, bold=True, font=BODY_FONT, latin=BODY_LATIN)
        elif tok.startswith("`") and tok.endswith("`") and len(tok) > 2:
            r = paragraph.add_run(tok[1:-1])
            set_run_font(r, size=size - 0.5, font=CODE_FONT, latin=CODE_FONT)
        elif tok.startswith("*") and tok.endswith("*") and len(tok) > 2:
            r = paragraph.add_run(tok[1:-1])
            set_run_font(r, size=size, italic=True, font=BODY_FONT, latin=BODY_LATIN)
        else:
            r = paragraph.add_run(tok)
            set_run_font(r, size=size, font=BODY_FONT, latin=BODY_LATIN)


def add_code(document, lines: list[str]):
    p = document.add_paragraph()
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.left_indent = Cm(0.4)
    p.paragraph_format.line_spacing = 1.0
    shade(p, "F2F2F2")
    for i, line in enumerate(lines):
        r = p.add_run(line)
        set_run_font(r, size=8.5, font=CODE_FONT, latin=CODE_FONT)
        if i != len(lines) - 1:
            r.add_break()


def add_table(document, rows: list[list[str]], aligns: list[str]):
    cols = max(len(r) for r in rows)
    table = document.add_table(rows=len(rows), cols=cols)
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = True
    for i, row in enumerate(rows):
        for j in range(cols):
            cell = table.cell(i, j)
            cell.text = ""
            p = cell.paragraphs[0]
            p.paragraph_format.space_before = Pt(1)
            p.paragraph_format.space_after = Pt(1)
            text = row[j] if j < len(row) else ""
            if i == 0:
                r = p.add_run(text)
                set_run_font(r, size=8.5, bold=True, color=(255, 255, 255),
                             font=BODY_FONT, latin=BODY_LATIN)
                shade(cell, "2F5496")
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            else:
                add_inline(p, text, size=8.5)
                if j < len(aligns):
                    p.alignment = {"c": WD_ALIGN_PARAGRAPH.CENTER,
                                   "r": WD_ALIGN_PARAGRAPH.RIGHT}.get(
                                       aligns[j], WD_ALIGN_PARAGRAPH.LEFT)
    # 表头重复
    tr = table.rows[0]._tr
    trPr = tr.get_or_add_trPr()
    tbl_header = OxmlElement("w:tblHeader")
    tbl_header.set(qn("w:val"), "true")
    trPr.append(tbl_header)
    document.add_paragraph().paragraph_format.space_after = Pt(2)


def add_image(document, path: Path, alt: str):
    if not path.exists():
        p = document.add_paragraph(f"[缺图] {alt} ({path})")
        return
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.add_run().add_picture(str(path), width=Cm(14.0))


def add_caption(document, text: str):
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_after = Pt(8)
    r = p.add_run(text)
    set_run_font(r, size=9, italic=True, color=(89, 89, 89), font=BODY_FONT, latin=BODY_LATIN)


# --------------------------------------------------------------------------
# Markdown 解析
# --------------------------------------------------------------------------
def split_row(line: str) -> list[str]:
    s = line.strip()
    if s.startswith("|"):
        s = s[1:]
    if s.endswith("|") and not s.endswith("\\|"):
        s = s[:-1]
    cells = re.split(r"(?<!\\)\|", s)
    return [c.strip().replace("\\|", "|") for c in cells]


def parse_aligns(line: str) -> list[str]:
    out = []
    for c in split_row(line):
        c = c.strip()
        if c.startswith(":") and c.endswith(":"):
            out.append("c")
        elif c.endswith(":"):
            out.append("r")
        else:
            out.append("l")
    return out


def render(document: Document, md: Path, first: bool, stats: dict):
    lines = md.read_text(encoding="utf-8").splitlines()
    i, n = 0, len(lines)
    pending_para: list[str] = []

    def flush_para():
        nonlocal pending_para
        if pending_para:
            p = document.add_paragraph()
            p.paragraph_format.space_after = Pt(4)
            p.paragraph_format.line_spacing = 1.35
            add_inline(p, " ".join(pending_para))
            pending_para = []

    while i < n:
        line = lines[i]
        stripped = line.strip()

        # 代码块
        if stripped.startswith("```"):
            flush_para()
            i += 1
            buf = []
            while i < n and not lines[i].strip().startswith("```"):
                buf.append(lines[i])
                i += 1
            add_code(document, buf)
            stats["code"] += 1
            i += 1
            continue

        # 水平线
        if stripped in ("---", "***", "___"):
            flush_para()
            i += 1
            continue

        # 标题
        m = RE_HEADING.match(stripped)
        if m:
            flush_para()
            level = len(m.group(1))
            text = strip_md(m.group(2))
            if level == 1:
                if first and not stats["title_done"]:
                    tp = document.add_heading(level=0)
                    tp.paragraph_format.page_break_before = True
                    r = tp.add_run(text)
                    set_run_font(r, size=22, bold=True, color=(31, 56, 100),
                                 font=HEAD_FONT, latin=HEAD_FONT)
                    stats["title_done"] = True
                else:
                    tp = document.add_heading(level=1)
                    tp.paragraph_format.page_break_before = True
                    r = tp.add_run(text)
                    set_run_font(r, size=17, bold=True, color=(31, 56, 100),
                                 font=HEAD_FONT, latin=HEAD_FONT)
            else:
                h = document.add_heading(level=min(level - 1, 3))
                r = h.add_run(text)
                size = {2: 14, 3: 12, 4: 11}[min(level, 4)]
                color = (47, 84, 150) if level <= 3 else (64, 64, 64)
                set_run_font(r, size=size, bold=True, color=color,
                             font=HEAD_FONT, latin=HEAD_FONT)
            stats["head"] += 1
            i += 1
            continue

        # 图片
        m = RE_IMAGE.match(stripped)
        if m:
            flush_para()
            add_image(document, (md.parent / m.group(2)).resolve(), m.group(1))
            stats["img"] += 1
            i += 1
            # 紧随其后的图注
            if i < n and lines[i].strip().startswith("*") and lines[i].strip().endswith("*"):
                add_caption(document, lines[i].strip().strip("*"))
                i += 1
            continue

        # 表格
        if stripped.startswith("|") and i + 1 < n and RE_TABLE_SEP.match(lines[i + 1].strip()):
            flush_para()
            header = split_row(stripped)
            aligns = parse_aligns(lines[i + 1])
            i += 2
            rows = [header]
            while i < n and lines[i].strip().startswith("|"):
                rows.append(split_row(lines[i].strip()))
                i += 1
            add_table(document, rows, aligns)
            stats["table"] += 1
            continue

        # 引用
        if stripped.startswith(">"):
            flush_para()
            text = stripped.lstrip(">").strip()
            p = document.add_paragraph()
            p.paragraph_format.left_indent = Cm(0.6)
            p.paragraph_format.space_before = Pt(2)
            p.paragraph_format.space_after = Pt(6)
            add_inline(p, text, size=9.5)
            for r in p.runs:
                r.font.color.rgb = RGBColor(89, 89, 89)
            stats["quote"] += 1
            i += 1
            continue

        # 无序列表
        m = RE_UL.match(stripped)
        if m:
            flush_para()
            p = document.add_paragraph()
            p.paragraph_format.left_indent = Cm(0.75)
            p.paragraph_format.first_line_indent = Cm(-0.45)
            p.paragraph_format.space_after = Pt(2)
            p.paragraph_format.line_spacing = 1.3
            p.add_run("•  ")
            add_inline(p, m.group(1))
            i += 1
            continue

        # 有序列表（保留原编号）
        m = RE_OL.match(stripped)
        if m:
            flush_para()
            p = document.add_paragraph()
            p.paragraph_format.left_indent = Cm(0.9)
            p.paragraph_format.first_line_indent = Cm(-0.6)
            p.paragraph_format.space_after = Pt(2)
            p.paragraph_format.line_spacing = 1.3
            r = p.add_run(f"{m.group(1)}.  ")
            set_run_font(r, size=10.5, bold=True, font=BODY_FONT, latin=BODY_LATIN)
            add_inline(p, m.group(2))
            i += 1
            continue

        if not stripped:
            flush_para()
            i += 1
            continue

        pending_para.append(stripped)
        i += 1

    flush_para()


# --------------------------------------------------------------------------
# 文档骨架
# --------------------------------------------------------------------------
def setup_styles(document: Document):
    st = document.styles["Normal"]
    st.font.name = BODY_LATIN
    st.font.size = Pt(10.5)
    st.element.rPr.rFonts.set(qn("w:eastAsia"), BODY_FONT)
    st.paragraph_format.line_spacing = 1.35
    st.paragraph_format.space_after = Pt(4)

    for name in ("Heading 1", "Heading 2", "Heading 3"):
        s = document.styles[name]
        s.font.name = HEAD_FONT
        s.element.rPr.rFonts.set(qn("w:eastAsia"), HEAD_FONT)
        s.font.color.rgb = RGBColor(0x1F, 0x38, 0x64)
        s.paragraph_format.space_before = Pt(12)
        s.paragraph_format.space_after = Pt(6)
        s.paragraph_format.keep_with_next = True


def setup_page(document: Document, title: str):
    sec = document.sections[0]
    sec.page_height = Cm(29.7)
    sec.page_width = Cm(21.0)
    sec.top_margin = Cm(2.4)
    sec.bottom_margin = Cm(2.2)
    sec.left_margin = Cm(2.4)
    sec.right_margin = Cm(2.2)

    # 页眉
    hp = sec.header.paragraphs[0]
    hp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = hp.add_run(title)
    set_run_font(r, size=9, color=(128, 128, 128), font=BODY_FONT, latin=BODY_LATIN)

    # 页脚页码
    fp = sec.footer.paragraphs[0]
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = fp.add_run("第 ")
    set_run_font(r, size=9, font=BODY_FONT, latin=BODY_LATIN)
    add_field(fp, "PAGE", "1")
    r = fp.add_run(" 页")
    set_run_font(r, size=9, font=BODY_FONT, latin=BODY_LATIN)


def add_cover(document: Document):
    for _ in range(3):
        document.add_paragraph()
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run("表贴式 PMSM 无位置传感器控制")
    set_run_font(r, size=28, bold=True, color=(31, 56, 100), font=HEAD_FONT, latin=HEAD_FONT)
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run("技术方案与 Kintex-7 FPGA 实现")
    set_run_font(r, size=20, bold=True, color=(47, 84, 150), font=HEAD_FONT, latin=HEAD_FONT)

    for _ in range(2):
        document.add_paragraph()

    info = [
        ("目标器件", "Xilinx Kintex-7 XC7K325TFFG900-2"),
        ("控制平台", "100 MHz 控制时钟，25 kHz PWM / 电流环"),
        ("算法", "估计 dq 系 EEMF 观测器 + 归一化 PLL（16 级 CORDIC 鉴相）"),
        ("文档版本", "V0.1 方案评审稿"),
        ("配套", "model/obs_ref.py（定点模型）、model/run_obs_sim.py（闭环验证）"),
    ]
    for k, v in info:
        p = document.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = p.add_run(f"{k}：")
        set_run_font(r, size=11, bold=True, font=BODY_FONT, latin=BODY_LATIN)
        r = p.add_run(v)
        set_run_font(r, size=11, font=BODY_FONT, latin=BODY_LATIN)

    document.add_page_break()


def strip_md(text: str) -> str:
    """去掉标题里的行内标记（`code`、**粗体**）。"""
    return text.replace("**", "").replace("`", "").strip()


def scan_headings(md: Path) -> list[tuple[int, str]]:
    """收集标题（跳过代码块内的 #）。"""
    out, in_code = [], False
    for line in md.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if s.startswith("```"):
            in_code = not in_code
            continue
        if in_code:
            continue
        m = RE_HEADING.match(s)
        if m:
            out.append((len(m.group(1)), strip_md(m.group(2))))
    return out


def add_toc(document: Document, entries: list[tuple[int, str]]):
    p = document.add_paragraph()
    r = p.add_run("目　录")
    set_run_font(r, size=16, bold=True, color=(31, 56, 100), font=HEAD_FONT, latin=HEAD_FONT)
    p.paragraph_format.space_after = Pt(10)

    for level, text in entries:
        if level > 2:
            continue                      # 目录只列到二级，避免过长
        p = document.add_paragraph()
        if level == 1:
            p.paragraph_format.space_before = Pt(12)
            p.paragraph_format.space_after = Pt(4)
            r = p.add_run(text)
            set_run_font(r, size=11.5, bold=True, color=(31, 56, 100),
                         font=HEAD_FONT, latin=HEAD_FONT)
            continue
        p.paragraph_format.space_after = Pt(1)
        p.paragraph_format.space_before = Pt(2 if level == 2 else 0)
        p.paragraph_format.left_indent = Cm(0.0 if level == 2 else 0.9)
        r = p.add_run(text)
        set_run_font(r, size=10.5 if level == 2 else 9.5, bold=(level == 2),
                     color=(31, 56, 100) if level == 2 else (89, 89, 89),
                     font=BODY_FONT, latin=BODY_LATIN)
    p.paragraph_format.space_after = Pt(6)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()

    document = Document()
    setup_styles(document)
    setup_page(document, "表贴式 PMSM 无感控制技术方案 · Kintex-7")
    document.core_properties.title = "表贴式 PMSM 无位置传感器控制技术方案与 FPGA 实现"
    document.core_properties.author = "ZJUcxy"
    document.core_properties.subject = "无感控制 / EEMF 观测器 / Kintex-7"

    add_cover(document)

    toc_entries: list[tuple[int, str]] = []
    for part in PARTS:
        toc_entries += scan_headings(part)
    add_toc(document, toc_entries)

    stats = {"head": 0, "table": 0, "code": 0, "img": 0, "quote": 0, "title_done": False}
    for idx, part in enumerate(PARTS):
        render(document, part, idx == 0, stats)

    document.save(OUT)
    print(f"[ok] {OUT} ({OUT.stat().st_size/1024:.0f} KB)")
    print(f"     标题 {stats['head']}，表格 {stats['table']}，代码块 {stats['code']}，"
          f"图 {stats['img']}，引用 {stats['quote']}")

    # 结构自检
    check = Document(OUT)
    h = sum(1 for p in check.paragraphs if p.style.name.startswith("Heading"))
    t = len(check.tables)
    pics = len(check.inline_shapes)
    print(f"[check] 段落 {len(check.paragraphs)}，Heading {h}，表格 {t}，内嵌图 {pics}")
    assert t == stats["table"], "表格数量不一致"
    assert pics == stats["img"], "图片数量不一致"
    print("[check] OK")


if __name__ == "__main__":
    main()
