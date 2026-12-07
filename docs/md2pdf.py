# -*- coding: utf-8 -*-
"""纯标准库 Markdown -> PDF（A4，嵌入中文字体，支持表格/代码块/引用/标题）。
不依赖 fpdf/reportlab，也不需要浏览器。
"""
import re
import struct
import sys
import zlib
from pathlib import Path

SRC = Path(sys.argv[1])
OUT = Path(sys.argv[2])

# ============================================================
# 1. 字体：解析 TrueType，取得 cmap 与宽度表，供 CID 字体嵌入
# ============================================================
FONT_CANDIDATES = [
    r"C:\Windows\Fonts\msyh.ttc",     # 微软雅黑
    r"C:\Windows\Fonts\simsun.ttc",   # 宋体
    r"C:\Windows\Fonts\simhei.ttf",   # 黑体
    r"C:\Windows\Fonts\Deng.ttf",     # 等线
]
MONO_CANDIDATES = [
    r"C:\Windows\Fonts\consola.ttf",
    r"C:\Windows\Fonts\consolab.ttf",
    r"C:\Windows\Fonts\CascadiaCode.ttf",
]


def find_font(cands):
    for c in cands:
        p = Path(c)
        if p.exists():
            return p
    raise SystemExit("no font found")


def load_ttf(path: Path):
    """读取 TTF/TTC 第一个 face 的 head/hhea/maxp/hmtx/cmap 关键表。
    返回 (ttf_bytes, units_per_em, ascent, descent, widths_by_face_index,
          sorted_gids, cmap_unicode_to_gid)
    简化处理：只解析 format 4 与 format 12 cmap。
    """
    data = path.read_bytes()
    base = 0
    if data[:4] == b"ttcf":
        num = struct.unpack(">I", data[8:12])[0]
        base = struct.unpack(">I", data[12:16])[0]

    numTables = struct.unpack(">H", data[base + 4: base + 6])[0]
    tables = {}
    for i in range(numTables):
        off = base + 12 + i * 16
        tag = data[off: off + 4]
        t_off, t_len = struct.unpack(">II", data[off + 8: off + 16])
        tables[tag] = (t_off, t_len)

    head = tables[b"head"][0]
    units_per_em = struct.unpack(">H", data[head + 18: head + 20])[0]

    hhea = tables[b"hhea"][0]
    ascent, descent = struct.unpack(">hh", data[hhea + 4: hhea + 8])
    num_hmetrics = struct.unpack(">H", data[hhea + 34: hhea + 36])[0]

    maxp = tables[b"maxp"][0]
    num_glyphs = struct.unpack(">H", data[maxp + 4: maxp + 6])[0]

    hmtx = tables[b"hmtx"][0]
    widths = []
    for gid in range(min(num_hmetrics, num_glyphs)):
        adv = struct.unpack(">H", data[hmtx + gid * 4: hmtx + gid * 4 + 2])[0]
        widths.append(adv)
    if num_glyphs > num_hmetrics:
        last = widths[-1] if widths else 0
        widths.extend([last] * (num_glyphs - num_hmetrics))

    cmap_off = tables[b"cmap"][0]
    n_sub = struct.unpack(">H", data[cmap_off + 2: cmap_off + 4])[0]
    best = None
    for i in range(n_sub):
        rec = cmap_off + 4 + i * 8
        pid, eid, sub = struct.unpack(">HHI", data[rec: rec + 8])
        cand = cmap_off + sub
        fmt = struct.unpack(">H", data[cand: cand + 2])[0]
        # 优先 3,10 (fmt12) 再 3,1 (fmt4)
        score = {12: 3, 4: 2}.get(fmt, 0)
        if score and (best is None or score > best[0]):
            best = (score, cand, fmt)

    if best is None:
        raise SystemExit("no usable cmap")

    _, csub, cfmt = best
    cmap = {}
    if cfmt == 4:
        segX2 = struct.unpack(">H", data[csub + 6: csub + 8])[0]
        seg = segX2 // 2
        end_o = csub + 14
        start_o = end_o + segX2 + 2
        delta_o = start_o + segX2
        range_o = delta_o + segX2
        for s in range(seg):
            end = struct.unpack(">H", data[end_o + s * 2: end_o + s * 2 + 2])[0]
            start = struct.unpack(">H", data[start_o + s * 2: start_o + s * 2 + 2])[0]
            delta = struct.unpack(">H", data[delta_o + s * 2: delta_o + s * 2 + 2])[0]
            ro = struct.unpack(">H", data[range_o + s * 2: range_o + s * 2 + 2])[0]
            if start == 0xFFFF:
                continue
            for c in range(start, end + 1):
                if c == 0xFFFF:
                    continue
                if ro == 0:
                    gid = (c + delta) & 0xFFFF
                else:
                    gi = range_o + s * 2 + ro + (c - start) * 2
                    if gi + 2 > len(data):
                        continue
                    gid = struct.unpack(">H", data[gi: gi + 2])[0]
                    if gid:
                        gid = (gid + delta) & 0xFFFF
                if gid:
                    cmap[c] = gid
    else:  # fmt 12
        nGroups = struct.unpack(">I", data[csub + 12: csub + 16])[0]
        for g in range(nGroups):
            o = csub + 16 + g * 12
            sc, ec, sg = struct.unpack(">III", data[o: o + 12])
            if ec - sc > 0x11000:
                continue
            for c in range(sc, ec + 1):
                cmap[c] = sg + (c - sc)

    return data, units_per_em, ascent, descent, widths, cmap


class Font:
    def __init__(self, path: Path, tag: str):
        (self.data, self.upem, self.ascent, self.descent,
         self.widths, self.cmap) = load_ttf(path)
        self.tag = tag
        self.name = "CIDFont_" + tag
        # 用到的字符集合（随文档增长）
        self.used = set()

    def gid(self, ch):
        return self.cmap.get(ord(ch), 0)

    def width_1000(self, ch):
        g = self.gid(ch)
        if g < len(self.widths):
            return self.widths[g] * 1000 / self.upem
        return 500.0

    def str_width(self, s, size):
        return sum(self.width_1000(c) for c in s) / 1000.0 * size


def hex_utf16be(ch):
    b = ch.encode("utf-16-be")
    return b.hex().upper()


def cid_hex(ch, font):
    """把字符转成 PDF 内容流里的 CID 十六进制串。
    因为使用 /CIDToGIDMap /Identity，CID 必须等于真实 Glyph ID，
    否则 /W 宽度数组查不到，查看器会回退成全宽（1em）导致排版错乱。
    """
    g = font.gid(ch)
    return f"{g:04X}"


# 缺字形时的替代写法（Windows 全部中文字体都不含这些符号）
FALLBACK_TEXT = {
    "\u26a0\ufe0f": "【注意】",
    "\u26a0": "【注意】",
    "\ufe0f": "",
    "\u2713": "√",       # U+221A 有字形
    "\u2213": "干",       # 极小概率出现；真正替换在源码层做
    "\u25ba": ">",
    "\u25c4": "<",
}


def fallback_char(ch, font):
    """返回 (实际字符, 目标字体)。缺字形时做替换或跨字体回退。"""
    if font.gid(ch) != 0:
        return ch, font
    if ch in FALLBACK_TEXT:
        rep = FALLBACK_TEXT[ch]
        if rep:
            return rep, font
        return "", font
    # 跨字体回退：正文里缺的字，代码字体可能有（反之亦然）
    other = MONO_GLOBAL if font is BODY_GLOBAL else BODY_GLOBAL
    if other is not None and other.gid(ch) != 0:
        return ch, other
    return "", font


# ============================================================
# 2. 极简 PDF 对象写入器
# ============================================================
class PDFBuilder:
    def __init__(self):
        self.objs = {}   # num -> bytes
        self.next = 1

    def add(self, payload):
        n = self.next
        self.next += 1
        self.objs[n] = payload
        return n

    def reserve(self):
        n = self.next
        self.next += 1
        self.objs[n] = b""
        return n

    def set(self, n, payload):
        self.objs[n] = payload

    def out(self, path, root):
        buf = bytearray()
        buf += b"%PDF-1.7\n%\xe2\xe3\xcf\xd3\n"
        offsets = {}
        for n in sorted(self.objs):
            offsets[n] = len(buf)
            buf += f"{n} 0 obj\n".encode()
            buf += self.objs[n]
            buf += b"\nendobj\n"
        xref = len(buf)
        maxn = self.next
        buf += f"xref\n0 {maxn}\n".encode()
        buf += b"0000000000 65535 f \n"
        for n in range(1, maxn):
            off = offsets.get(n, 0)
            buf += f"{off:010d} 00000 n \n".encode()
        buf += (f"trailer\n<< /Size {maxn} /Root {root} 0 R >>\n"
                f"startxref\n{xref}\n%%EOF\n").encode()
        path.write_bytes(bytes(buf))


# ============================================================
# 3. Markdown 解析（块级）
# ============================================================
def parse_blocks(text):
    lines = text.split("\n")
    blocks = []
    i, n = 0, len(lines)
    while i < n:
        ln = lines[i]
        st = ln.strip()

        if st.startswith("```"):
            i += 1
            buf = []
            while i < n and not lines[i].strip().startswith("```"):
                buf.append(lines[i])
                i += 1
            i += 1
            blocks.append(("code", "\n".join(buf)))
            continue

        if st == "":
            i += 1
            continue

        if st == "---":
            blocks.append(("hr", None))
            i += 1
            continue

        m = re.match(r"^(#{1,6})\s+(.*)$", st)
        if m:
            blocks.append(("h", (len(m.group(1)), m.group(2))))
            i += 1
            continue

        if st.startswith("|"):
            rows = []
            while i < n and lines[i].strip().startswith("|"):
                rows.append(lines[i].strip())
                i += 1
            body = [r for r in rows if not re.match(r"^\|[\s:\-\|]+\|?$", r)]
            grid = []
            for r in body:
                cells = [c.strip() for c in r.strip().strip("|").split("|")]
                grid.append(cells)
            blocks.append(("table", grid))
            continue

        if st.startswith(">"):
            buf = []
            while i < n and lines[i].strip().startswith(">"):
                buf.append(re.sub(r"^\s*>\s?", "", lines[i]))
                i += 1
            blocks.append(("quote", buf))
            continue

        if re.match(r"^\s*[-*+]\s+", ln):
            items = []
            while i < n and re.match(r"^\s*[-*+]\s+", lines[i]):
                items.append(re.sub(r"^\s*[-*+]\s+", "", lines[i]))
                i += 1
            blocks.append(("ul", items))
            continue

        if re.match(r"^\s*\d+\.\s+", ln):
            items = []
            while i < n and re.match(r"^\s*\d+\.\s+", lines[i]):
                items.append(re.sub(r"^\s*\d+\.\s+", "", lines[i]))
                i += 1
            blocks.append(("ol", items))
            continue

        buf = []
        while i < n:
            s2 = lines[i].strip()
            if (s2 == "" or s2.startswith("#") or s2.startswith("```")
                    or s2.startswith("|") or s2.startswith(">") or s2 == "---"
                    or re.match(r"^\s*[-*+]\s+", lines[i])
                    or re.match(r"^\s*\d+\.\s+", lines[i])):
                break
            buf.append(s2)
            i += 1
        if buf:
            blocks.append(("p", " ".join(buf)))
    return blocks


# ============================================================
# 4. 行内样式解析：返回 (text, bold, italic, code) 片段列表
# ============================================================
INLINE_RE = re.compile(
    r"(`[^`]+`)"            # code
    r"|(\*\*[^*]+\*\*)"     # bold
    r"|(\*[^*\s][^*]*\*)"   # italic
    r"|(\[[^\]]+\]\([^)]+\))"  # link
)


def parse_inline(s):
    out = []
    pos = 0
    for m in INLINE_RE.finditer(s):
        if m.start() > pos:
            out.append((s[pos:m.start()], "n"))
        tok = m.group(0)
        if tok.startswith("`"):
            out.append((tok[1:-1], "code"))
        elif tok.startswith("**"):
            out.append((tok[2:-2], "b"))
        elif tok.startswith("*"):
            out.append((tok[1:-1], "i"))
        else:
            mm = re.match(r"\[([^\]]+)\]\(([^)]+)\)", tok)
            out.append((mm.group(1), "link"))
        pos = m.end()
    if pos < len(s):
        out.append((s[pos:], "n"))
    return out


# ============================================================
# 5. 版面排版
# ============================================================
PAGE_W, PAGE_H = 595.28, 841.89   # A4 pt
M_L, M_R, M_T, M_B = 45.0, 45.0, 52.0, 52.0
CONTENT_W = PAGE_W - M_L - M_R

BLACK = (0.12, 0.12, 0.12)
C_DARK = (0.09, 0.24, 0.38)
C_BLUE = (0.12, 0.31, 0.47)
C_GRAY = (0.35, 0.35, 0.35)
C_RULE = (0.70, 0.76, 0.82)
C_CODEBG = (0.965, 0.975, 0.985)
C_CODEC = (0.12, 0.12, 0.12)
C_QUOTEBG = (1.0, 0.98, 0.94)
C_QUOTEBAR = (0.85, 0.64, 0.25)
C_THBG = (0.87, 0.91, 0.95)
C_ALT = (0.975, 0.98, 0.985)
C_CODEINL = (0.72, 0.18, 0.15)


class Layout:
    def __init__(self, body_font, mono_font):
        self.bf = body_font
        self.mf = mono_font
        self.pages = []          # list of content streams (bytearray)
        self.cur = bytearray()
        self.y = PAGE_H - M_T
        self.pages.append(self.cur)

    # ---- 基础绘制操作 ----
    def esc(self, s):
        return (s.replace("\\", r"\\").replace("(", r"\(")
                 .replace(")", r"\)").replace("\r", ""))

    def new_page(self):
        self.cur = bytearray()
        self.pages.append(self.cur)
        self.y = PAGE_H - M_T

    def ensure(self, h):
        if self.y - h < M_B:
            self.new_page()
            return True
        return False

    def set_fill(self, rgb):
        self.cur += f"{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} rg\n".encode()

    def set_stroke(self, rgb, w=0.6):
        self.cur += f"{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} RG\n{w} w\n".encode()

    def rect(self, x, y, w, h, fill=None, stroke=None):
        if fill:
            self.set_fill(fill)
            self.cur += f"{x:.2f} {y:.2f} {w:.2f} {h:.2f} re f\n".encode()
        if stroke:
            self.set_stroke(stroke)
            self.cur += f"{x:.2f} {y:.2f} {w:.2f} {h:.2f} re S\n".encode()

    def line(self, x1, y1, x2, y2, rgb, w=0.6):
        self.set_stroke(rgb, w)
        self.cur += f"{x1:.2f} {y1:.2f} m {x2:.2f} {y2:.2f} l S\n".encode()

    def text(self, x, y, s, font, size, rgb=BLACK):
        if not s:
            return
        for ch in s:
            font.used.add(ch)
        self.set_fill(rgb)
        self.cur += (f"BT /{font.name} {size:.2f} Tf "
                     f"{x:.2f} {y:.2f} Td <{''.join(cid_hex(c, font) for c in s)}> Tj ET\n").encode()

    def text_mixed(self, x, y, s, size, rgb=BLACK):
        """按字形可用性把字符串切成若干段，分别用等宽/正文字体绘制。
        用于代码块里的中文注释（Consolas 无 CJK 字形）。
        """
        if not s:
            return
        cx = x
        buf = []
        cur_font = None
        for ch in s:
            if self.mf.gid(ch) != 0:
                f = self.mf
            elif self.bf.gid(ch) != 0:
                f = self.bf
            else:
                f = None      # 两者都缺：跳过（已在上游替换）
            if f is None:
                if buf:
                    self.text(cx, y, "".join(buf), cur_font, size, rgb)
                    cx += cur_font.str_width("".join(buf), size)
                    buf = []
                    cur_font = None
                continue
            if cur_font is None:
                cur_font = f
            if f is not cur_font:
                if buf:
                    self.text(cx, y, "".join(buf), cur_font, size, rgb)
                    cx += cur_font.str_width("".join(buf), size)
                buf = [ch]
                cur_font = f
            else:
                buf.append(ch)
        if buf:
            self.text(cx, y, "".join(buf), cur_font, size, rgb)

    # ---- 断行 ----
    def wrap(self, s, font, size, maxw):
        """按字符断行（中文逐字可断；对 ASCII 串尽量在边界断）"""
        lines = []
        cur = ""
        curw = 0.0
        for ch in s:
            w = font.width_1000(ch) / 1000.0 * size
            if curw + w > maxw and cur:
                # 尝试在空格处回退
                if " " in cur and chr(ord(ch)) not in "，。、；：）」』】":
                    idx = cur.rfind(" ")
                    if idx > len(cur) * 0.5:
                        lines.append(cur[:idx])
                        cur = cur[idx + 1:] + ch
                        curw = font.str_width(cur, size)
                        continue
                lines.append(cur)
                cur = ch
                curw = w
            else:
                cur += ch
                curw += w
        if cur:
            lines.append(cur)
        return lines

    # ---- 行内片段 -> 视觉行 ----
    def layout_inline(self, s, size, maxw, font):
        """返回视觉行列表，每行是 [(txt, style, x_offset, w)]"""
        # 留 3% 安全余量：字体度量与实际渲染存在细微偏差，
        # 不留余量会让行尾字符压到边界外。
        maxw = maxw * 0.97
        segs = parse_inline(s)
        vis = []   # 视觉行
        line = []
        x = 0.0
        for txt, style in segs:
            if style == "code":
                f = self.mf
                fs = size * 0.92
            else:
                f = font
                fs = size
            # 逐字排版（内联代码里可能含中文，宽度按实际可用字体计算）
            word = ""
            for ch in txt:
                if style == "code" and self.mf.gid(ch) == 0 and self.bf.gid(ch) != 0:
                    cw = self.bf.width_1000(ch) / 1000.0 * fs
                else:
                    cw = f.width_1000(ch) / 1000.0 * fs
                if x + cw > maxw and (line or word):
                    if word:
                        line.append((word, style, fs))
                        word = ""
                    vis.append(line)
                    line = []
                    x = 0.0
                word += ch
                x += cw
            if word:
                line.append((word, style, fs))
        if line:
            vis.append(line)
        return vis

    def draw_inline_line(self, x, y, segs, size, base_rgb=BLACK):
        cx = x
        for txt, style, fs in segs:
            if style == "code":
                # 内联代码可能含中文（如注释片段），需按字形可用性混排
                w = 0.0
                for ch in txt:
                    if self.mf.gid(ch) != 0:
                        w += self.mf.width_1000(ch) / 1000.0 * fs
                    elif self.bf.gid(ch) != 0:
                        w += self.bf.width_1000(ch) / 1000.0 * fs
                self.rect(cx - 0.6, y - fs * 0.22, w + 1.2, fs * 1.16,
                          fill=(0.95, 0.955, 0.965))
                self.text_mixed(cx, y, txt, fs, C_CODEINL)
                cx += w
            elif style == "b":
                self.text(cx, y, txt, self.bf, fs, C_DARK)
                cx += self.bf.str_width(txt, fs)
            elif style == "link":
                self.text(cx, y, txt, self.bf, fs, (0.12, 0.42, 0.78))
                cx += self.bf.str_width(txt, fs)
            elif style == "i":
                self.text(cx, y, txt, self.bf, fs, (0.28, 0.28, 0.28))
                cx += self.bf.str_width(txt, fs)
            else:
                self.text(cx, y, txt, self.bf, fs, base_rgb)
                cx += self.bf.str_width(txt, fs)
        return cx

    # ---- 各类块 ----
    def para(self, s, size=10.5, indent=0.0, rgb=BLACK, lead=None):
        lead = lead or size * 1.62
        maxw = CONTENT_W - indent
        vis = self.layout_inline(s, size, maxw, self.bf)
        for segs in vis:
            self.ensure(lead)
            self.y -= lead
            self.draw_inline_line(M_L + indent, self.y + lead * 0.26, segs, size, rgb)

    def heading(self, level, s):
        txt = re.sub(r"\*\*|\*|`", "", s)
        if level == 1:
            self.ensure(120)
            self.y -= 6
            size = 21.0
            self.ensure(size * 2)
            self.y -= size * 1.5
            w = self.bf.str_width(txt, size)
            x = M_L + (CONTENT_W - w) / 2
            self.text(x, self.y, txt, self.bf, size, C_BLUE)
            self.y -= size * 0.5
            self.line(M_L, self.y, PAGE_W - M_R, self.y, C_BLUE, 2.0)
            self.y -= 16
        elif level == 2:
            self.ensure(90)
            self.y -= 12
            size = 14.5
            # 背景条（需要在已知高度后绘制，先预留）
            vis = self.layout_inline(s, size, CONTENT_W - 14, self.bf)
            h = len(vis) * size * 1.5 + 7
            self.ensure(h + 6)
            top = self.y
            self.rect(M_L, self.y - h, CONTENT_W, h, fill=(0.93, 0.95, 0.975))
            self.rect(M_L, self.y - h, 3.4, h, fill=C_BLUE)
            yy = self.y - size * 1.15
            for segs in vis:
                self.draw_inline_line(M_L + 11, yy, segs, size, C_DARK)
                yy -= size * 1.5
            self.y = top - h - 9
        elif level == 3:
            self.ensure(52)
            self.y -= 11
            size = 12.2
            vis = self.layout_inline(s, size, CONTENT_W, self.bf)
            for segs in vis:
                self.ensure(size * 1.6)
                self.y -= size * 1.45
                self.draw_inline_line(M_L, self.y, segs, size, C_BLUE)
            self.y -= 3
        else:
            self.ensure(40)
            self.y -= 8
            size = 10.8
            vis = self.layout_inline(s, size, CONTENT_W, self.bf)
            for segs in vis:
                self.ensure(size * 1.5)
                self.y -= size * 1.4
                self.draw_inline_line(M_L, self.y, segs, size, (0.16, 0.37, 0.55))
            self.y -= 2

    def code_block(self, code):
        size = 8.0
        lead = size * 1.45
        # 可用宽度必须扣掉：左内边距 7pt + 右边距 4pt + 边框余量
        maxw = CONTENT_W - 12
        # 预断行（宽度按字符实际可用字体计算，CJK 注释会比等宽字符宽）
        all_lines = []
        for raw in code.replace("\t", "    ").split("\n"):
            if raw == "":
                all_lines.append("")
                continue
            cur = ""
            curw = 0.0
            for ch in raw:
                if self.mf.gid(ch) != 0:
                    f = self.mf
                    cw = self.mf.width_1000(ch) / 1000.0 * size
                elif self.bf.gid(ch) != 0:
                    cw = self.bf.width_1000(ch) / 1000.0 * size
                else:
                    cw = 0.0
                if curw + cw > maxw and cur:
                    all_lines.append(cur)
                    cur = ch
                    curw = cw
                else:
                    cur += ch
                    curw += cw
            if cur:
                all_lines.append(cur)
        pad = 3.5
        self.y -= 4
        # 分页切块
        idx = 0
        while idx < len(all_lines):
            avail = self.y - M_B
            can = int((avail - pad * 2) / lead)
            if can < 6:
                self.new_page()
                continue
            chunk = all_lines[idx: idx + can]
            h = len(chunk) * lead + pad * 2
            self.rect(M_L, self.y - h, CONTENT_W, h, fill=C_CODEBG,
                      stroke=(0.84, 0.87, 0.90))
            self.rect(M_L, self.y - h, 2.6, h, fill=(0.42, 0.56, 0.70))
            yy = self.y - pad - size
            for cl in chunk:
                if cl:
                    # 代码块里混有中文注释：Consolas 无 CJK 字形，
                    # 需要逐段按可用字体绘制，否则中文会变成空白。
                    self.text_mixed(M_L + 7, yy, cl, size, C_CODEC)
                yy -= lead
            self.y -= h + 6
            idx += len(chunk)
            if idx < len(all_lines):
                self.new_page()

    def quote_block(self, linesbuf):
        size = 9.6
        lead = size * 1.55
        # 引用内的列表与段落
        items = []
        for ln in linesbuf:
            st = ln.strip()
            if st == "":
                continue
            m = re.match(r"^[-*+]\s+(.*)$", st)
            if m:
                items.append(("li", m.group(1)))
            else:
                items.append(("p", st))
        body_h = 0
        rendered = []
        for kind, txt in items:
            ind = 10 if kind == "li" else 0
            vis = self.layout_inline(txt, size, CONTENT_W - 20 - ind, self.bf)
            rendered.append((kind, ind, vis))
            body_h += len(vis) * lead + 3
        pad = 5
        total = body_h + pad * 2
        if total > self.y - M_B:
            self.new_page()
        top = self.y
        self.rect(M_L, self.y - total, CONTENT_W, total, fill=C_QUOTEBG)
        self.rect(M_L, self.y - total, 3.0, total, fill=C_QUOTEBAR)
        yy = self.y - pad - size * 0.9
        for kind, ind, vis in rendered:
            if kind == "li":
                self.text(M_L + 9, yy, "•", self.bf, size * 0.85, C_QUOTEBAR)
            for segs in vis:
                self.draw_inline_line(M_L + 18 + ind, yy, segs, size, (0.20, 0.20, 0.20))
                yy -= lead
            yy -= 2
        self.y = top - total - 7

    def table(self, grid):
        if not grid:
            return
        size = 8.6
        lead = size * 1.42
        ncol = max(len(r) for r in grid)
        grid = [r + [""] * (ncol - len(r)) for r in grid]

        # 列宽：按内容宽度比例分配，设下限
        weights = []
        for c in range(ncol):
            mx = 4
            for r in grid:
                plain = re.sub(r"\*\*|\*|`", "", r[c])
                mx = max(mx, min(len(plain), 34))
            weights.append(mx ** 0.85)
        tot = sum(weights)
        avail = CONTENT_W - 2
        colw = [max(26.0, avail * w / tot) for w in weights]
        scale = avail / sum(colw)
        colw = [w * scale for w in colw]

        # 每格断行
        cell_lines = []
        for ri, r in enumerate(grid):
            row = []
            for ci in range(ncol):
                f = self.bf
                fs = size
                vis = self.layout_inline(r[ci], fs, colw[ci] - 7, f)
                if not vis:
                    vis = [[]]
                row.append(vis)
            cell_lines.append(row)

        pad = 2.6
        self.y -= 3
        ri = 0
        while ri < len(cell_lines):
            # 收集本页能放下的行
            block = []
            h_total = 0
            while ri < len(cell_lines):
                rh = max(len(g) for g in cell_lines[ri]) * lead + pad * 2
                if h_total + rh > self.y - M_B - 6 and block:
                    break
                if h_total + rh > self.y - M_B - 6 and not block:
                    self.new_page()
                    continue
                block.append((ri, rh))
                h_total += rh
                ri += 1
                if h_total > self.y - M_B - 6:
                    break
            # 绘制
            top = self.y
            y_cur = top
            x_cur = M_L
            for k, (ridx, rh) in enumerate(block):
                is_head = (ridx == 0)
                if is_head:
                    self.rect(M_L, y_cur - rh, CONTENT_W, rh, fill=C_THBG)
                elif ridx % 2 == 0:
                    self.rect(M_L, y_cur - rh, CONTENT_W, rh, fill=C_ALT)
                # 单元格
                x_cur = M_L
                for ci in range(ncol):
                    vis = cell_lines[ridx][ci]
                    yy = y_cur - pad - size * 0.92
                    for segs in vis:
                        self.draw_inline_line(x_cur + 3.5, yy, segs, size,
                                              C_DARK if is_head else BLACK)
                        yy -= lead
                    x_cur += colw[ci]
                # 行线
                self.line(M_L, y_cur - rh, PAGE_W - M_R, y_cur - rh, C_RULE, 0.5)
                y_cur -= rh
            # 竖线
            x_cur = M_L
            for ci in range(ncol):
                self.line(x_cur, top, x_cur, y_cur, C_RULE, 0.5)
                x_cur += colw[ci]
            self.line(M_L + CONTENT_W, top, M_L + CONTENT_W, y_cur, C_RULE, 0.5)
            # 表头底线加粗
            if block and block[0][0] == 0:
                hh = block[0][1]
                self.line(M_L, top - hh, PAGE_W - M_R, top - hh, C_BLUE, 1.1)
            self.y = y_cur - 8

    def hr(self):
        self.ensure(20)
        self.y -= 8
        self.line(M_L, self.y, PAGE_W - M_R, self.y, C_RULE, 0.7)
        self.y -= 8

    def list_block(self, items, ordered):
        size = 10.5
        lead = size * 1.6
        for k, it in enumerate(items):
            marker = f"{k+1}." if ordered else "•"
            ind = 14.0
            vis = self.layout_inline(it, size, CONTENT_W - ind - 2, self.bf)
            self.ensure(lead)
            self.y -= lead
            self.text(M_L + 1.5, self.y + lead * 0.26, marker, self.bf,
                      size * 0.92, C_BLUE if ordered else C_QUOTEBAR)
            for j, segs in enumerate(vis):
                if j > 0:
                    self.ensure(lead)
                    self.y -= lead
                self.draw_inline_line(M_L + ind, self.y + lead * 0.26, segs, size)
            self.y -= 3


# ============================================================
# 6. 组装
# ============================================================
def main():
    body_path = find_font(FONT_CANDIDATES)
    mono_path = find_font(MONO_CANDIDATES)
    bf = Font(body_path, "F1")
    mf = Font(mono_path, "F2")

    text = SRC.read_text(encoding="utf-8")
    blocks = parse_blocks(text)

    # 提取文档 H1 标题作为页脚文字，提前加入 bf.used 确保字形宽度与 ToUnicode 完整
    doc_title = "STM32 双轮自平衡车：控制理论与排障实战讲义"
    for kind, payload in blocks:
        if kind == "h" and payload[0] == 1:
            doc_title = re.sub(r"\*\*|\*|`", "", payload[1]).strip()
            break
    for ch in doc_title + "0123456789 /":
        bf.used.add(ch)

    lay = Layout(bf, mf)
    for kind, payload in blocks:
        if kind == "h":
            lay.heading(payload[0], payload[1])
        elif kind == "p":
            lay.para(payload)
        elif kind == "code":
            lay.code_block(payload)
        elif kind == "quote":
            lay.quote_block(payload)
        elif kind == "table":
            lay.table(payload)
        elif kind == "ul":
            lay.list_block(payload, False)
        elif kind == "ol":
            lay.list_block(payload, True)
        elif kind == "hr":
            lay.hr()

    # ---- 构建 PDF ----
    pdf = PDFBuilder()
    n_pages = len(lay.pages)
    print(f"pages: {n_pages}")

    # 字体对象（用 FlateDecode 压缩，体积可降 50%+）
    bf_z = zlib.compress(bf.data, 9)
    mf_z = zlib.compress(mf.data, 9)
    bf_file = pdf.add(b"<< /Length " + str(len(bf_z)).encode() +
                      b" /Filter /FlateDecode /Length1 " + str(len(bf.data)).encode() +
                      b" >>\nstream\n" + bf_z + b"\nendstream")
    mf_file = pdf.add(b"<< /Length " + str(len(mf_z)).encode() +
                      b" /Filter /FlateDecode /Length1 " + str(len(mf.data)).encode() +
                      b" >>\nstream\n" + mf_z + b"\nendstream")

    # 重建带 W 的 CID（先计算字符集 -> gid 宽度）
    def cid_obj(font, file_obj):
        # FontDescriptor 的度量必须用 1000 单位制（PDF 规范要求），
        # 而 TTF 的 ascent/descent 是 upem 单位，必须归一化。
        asc1000 = int(round(font.ascent * 1000 / font.upem))
        desc1000 = int(round(font.descent * 1000 / font.upem))
        desc = pdf.add(
            (f"<< /Type /FontDescriptor /FontName /{font.name} "
             f"/Flags 4 /FontBBox [0 {desc1000} 1000 900] /ItalicAngle 0 "
             f"/Ascent {asc1000} /Descent {desc1000} /CapHeight 700 "
             f"/StemV 80 /FontFile2 {file_obj} 0 R >>").encode())
        # 使用到的字符 -> gid（与内容流里写的 CID 一致）
        gids = sorted({font.gid(c) for c in font.used if font.gid(c) > 0})
        wparts = []
        for g in gids:
            wid = font.widths[g] * 1000 / font.upem if g < len(font.widths) else 500
            wparts.append(f"{g} [{int(round(wid))}]")
        warr = "[ " + " ".join(wparts) + " ]"
        cid = pdf.add(
            (f"<< /Type /Font /Subtype /CIDFontType2 /BaseFont /{font.name} "
             f"/CIDSystemInfo << /Registry (Adobe) /Ordering (Identity) /Supplement 0 >> "
             f"/FontDescriptor {desc} 0 R /DW 1000 /W {warr} "
             f"/CIDToGIDMap /Identity >>").encode())
        return cid

    bf_cid = cid_obj(bf, bf_file)
    mf_cid = cid_obj(mf, mf_file)

    def font_obj(cid, name, font):
        # 生成 ToUnicode CMap，保证文本可复制、可搜索
        g2u = {}
        for c in font.used:
            g = font.gid(c)
            if g > 0 and g not in g2u:
                g2u[g] = c
        lines_map = []
        for g in sorted(g2u):
            uni = g2u[g].encode("utf-16-be").hex().upper()
            lines_map.append(f"<{g:04X}> <{uni}>")
        n_bf = len(lines_map)
        # bfrange 用逐条 bfchar 简化
        chunks = []
        for i in range(0, n_bf, 100):
            part = lines_map[i:i + 100]
            chunks.append(f"{len(part)} beginbfchar\n" + "\n".join(part) + "\nendbfchar\n")
        cmap = (
            "/CIDInit /ProcSet findresource begin\n"
            "12 dict begin\nbegincmap\n"
            "/CIDSystemInfo << /Registry (Adobe) /Ordering (UCS) /Supplement 0 >> def\n"
            f"/CMapName /Adobe-Identity-UCS def\n/CMapType 2 def\n"
            "1 begincodespacerange\n<0000> <FFFF>\nendcodespacerange\n"
            + "".join(chunks) +
            "endcmap\nCMapName currentdict /CMap defineresource pop\nend\nend\n"
        )
        cm_z = zlib.compress(cmap.encode(), 9)
        tu = pdf.add(b"<< /Length " + str(len(cm_z)).encode() +
                     b" /Filter /FlateDecode >>\nstream\n" + cm_z + b"\nendstream")
        return pdf.add(
            (f"<< /Type /Font /Subtype /Type0 /BaseFont /{name} "
             f"/Encoding /Identity-H /DescendantFonts [{cid} 0 R] "
             f"/ToUnicode {tu} 0 R >>").encode())

    bf_obj = font_obj(bf_cid, bf.name, bf)
    mf_obj = font_obj(mf_cid, mf.name, mf)

    res = pdf.add(
        (f"<< /Font << /{bf.name} {bf_obj} 0 R /{mf.name} {mf_obj} 0 R >> "
         f"/ProcSet [/PDF /Text] >>").encode())

    pages_obj = pdf.reserve()
    parent = pdf.add(b"<< /Type /Pages /Kids [] /Count 0 >>")

    kids = []
    for idx, stream in enumerate(lay.pages):
        data = zlib.compress(bytes(stream), 9)
        content = pdf.add(b"<< /Length " + str(len(data)).encode() +
                          b" /Filter /FlateDecode >>\nstream\n" + data + b"\nendstream")
        # 页脚（按实际文字宽度右对齐，避免越界）
        pg_label = f"{idx+1} / {n_pages}"
        label_w = bf.str_width(pg_label, 8.2)
        foot_txt = doc_title
        footer = (f"BT /{bf.name} 8.2 Tf 0.55 0.55 0.55 rg "
                  f"{M_L:.2f} 26.5 Td <" +
                  "".join(cid_hex(c, bf) for c in foot_txt) +
                  f"> Tj ET BT /{bf.name} 8.2 Tf 0.55 0.55 0.55 rg "
                  f"{PAGE_W - M_R - label_w:.2f} 26.5 Td <" +
                  "".join(cid_hex(c, bf) for c in pg_label) +
                  "> Tj ET\n")
        fdata = zlib.compress(footer.encode(), 9)
        fcont = pdf.add(b"<< /Length " + str(len(fdata)).encode() +
                        b" /Filter /FlateDecode >>\nstream\n" + fdata + b"\nendstream")
        pg = pdf.add(
            (f"<< /Type /Page /Parent {parent} 0 R "
             f"/MediaBox [0 0 {PAGE_W:.2f} {PAGE_H:.2f}] "
             f"/Resources {res} 0 R /Contents [{content} 0 R {fcont} 0 R] >>").encode())
        kids.append(pg)

    kidstr = " ".join(f"{k} 0 R" for k in kids)
    pdf.set(parent, f"<< /Type /Pages /Kids [{kidstr}] /Count {len(kids)} >>".encode())
    root = pdf.add(f"<< /Type /Catalog /Pages {parent} 0 R >>".encode())
    pdf.set(pages_obj, b"<< >>")

    # 页脚使用了字体字符，需要重新生成字体（简单起见：此处 used 已包含页脚字符）
    OUT.write_bytes(b"")
    pdf.out(OUT, root)
    print("PDF written:", OUT)
    print("size:", OUT.stat().st_size, "bytes")
    print("fonts:", body_path.name, mono_path.name)
    print("glyphs used: body", len(bf.used), "mono", len(mf.used))


main()
