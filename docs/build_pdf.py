# -*- coding: utf-8 -*-
"""把教学章节 Markdown 渲染成适合 A4 打印的独立 HTML。
   只用标准库；针对教材实际用到的语法子集（代码块/表格/标题/引用/列表/行内强调）。
"""
import html
import re
import sys
from pathlib import Path

SRC = Path(sys.argv[1])
OUT = Path(sys.argv[2])

text = SRC.read_text(encoding="utf-8")
lines = text.split("\n")

# ---------------- 行内渲染 ----------------
def render_inline(s: str) -> str:
    # 先转义，再还原我们支持的标签
    s = html.escape(s, quote=False)

    # 行内代码 `code` （优先处理，避免内部内容被其它规则破坏）
    codes = []
    def stash(m):
        codes.append(m.group(1))
        return f"\x00CODE{len(codes)-1}\x00"
    s = re.sub(r"`([^`]+)`", stash, s)

    # 粗体 **text**
    s = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", s)
    # 斜体 *text*（前面不能是 *，避免误伤）
    s = re.sub(r"(?<![\*\w])\*([^\*\s][^\*]*?)\*(?!\*)", r"<em>\1</em>", s)
    # 链接 [text](url)
    s = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", r'<a href="\2">\1</a>', s)

    # 还原行内代码
    for i, c in enumerate(codes):
        s = s.replace(f"\x00CODE{i}\x00", f"<code>{c}</code>")
    return s


def render_block_simple(s: str) -> str:
    """引用块内部的简化渲染：段落 + 列表"""
    res = []
    for ln in s.split("\n"):
        st = ln.strip()
        if st == "":
            continue
        if re.match(r"^[-*+]\s+", st):
            item_txt = re.sub(r"^[-*+]\s+", "", st)
            res.append(f"<li>{render_inline(item_txt)}</li>")
        else:
            res.append(f"<p>{render_inline(st)}</p>")
    joined = "\n".join(res)
    joined = re.sub(r"(<li>.*?</li>)\n(?=<li>)", r"\1", joined, flags=re.S)
    joined = re.sub(r"((?:<li>.*?</li>)+)", r"<ul>\1</ul>", joined, flags=re.S)
    return joined


# ---------------- 块级渲染 ----------------
out = []
i = 0
n = len(lines)
# 代码块集合：记录每段是否属于 ``` 围栏
while i < n:
    line = lines[i]
    stripped = line.strip()

    # 围栏代码块
    if stripped.startswith("```"):
        i += 1
        buf = []
        while i < n and not lines[i].strip().startswith("```"):
            buf.append(lines[i])
            i += 1
        i += 1  # 跳过结束围栏
        code = html.escape("\n".join(buf))
        out.append(f'<pre class="code"><code>{code}</code></pre>')
        continue

    # 空行
    if stripped == "":
        out.append("")
        i += 1
        continue

    # 水平分隔线
    if stripped == "---":
        out.append('<hr class="sep"/>')
        i += 1
        continue

    # 标题
    m = re.match(r"^(#{1,6})\s+(.*)$", stripped)
    if m:
        level = len(m.group(1))
        content = m.group(2)
        # 去掉标题里可能的强调，转纯文本再渲染
        out.append(f"<h{level}>{render_inline(content)}</h{level}>")
        i += 1
        continue

    # 表格：连续以 | 开头的行
    if stripped.startswith("|"):
        rows = []
        while i < n and lines[i].strip().startswith("|"):
            rows.append(lines[i].strip())
            i += 1
        # 过滤分隔行 |---|---|
        body = [r for r in rows if not re.match(r"^\|[\s:\-\|]+\|?$", r)]
        out.append('<table>')
        for ri, r in enumerate(body):
            cells = [c.strip() for c in r.strip().strip("|").split("|")]
            tag = "th" if ri == 0 else "td"
            cells_html = "".join(f"<{tag}>{render_inline(c)}</{tag}>" for c in cells)
            out.append(f"<tr>{cells_html}</tr>")
        out.append("</table>")
        continue

    # 引用块（可多行，"> " 开头）
    if stripped.startswith(">"):
        buf = []
        while i < n and lines[i].strip().startswith(">"):
            buf.append(re.sub(r"^\s*>\s?", "", lines[i]))
            i += 1
        inner = "\n".join(buf)
        out.append('<blockquote>')
        out.append(render_block_simple(inner))
        out.append('</blockquote>')
        continue

    # 无序列表
    if re.match(r"^\s*[-*+]\s+", line):
        out.append("<ul>")
        while i < n and re.match(r"^\s*[-*+]\s+", lines[i]):
            item = re.sub(r"^\s*[-*+]\s+", "", lines[i])
            out.append(f"<li>{render_inline(item)}</li>")
            i += 1
        out.append("</ul>")
        continue

    # 有序列表
    if re.match(r"^\s*\d+\.\s+", line):
        out.append("<ol>")
        while i < n and re.match(r"^\s*\d+\.\s+", lines[i]):
            item = re.sub(r"^\s*\d+\.\s+", "", lines[i])
            out.append(f"<li>{render_inline(item)}</li>")
            i += 1
        out.append("</ol>")
        continue

    # 普通段落（合并连续非空行）
    buf = []
    while i < n:
        s2 = lines[i].strip()
        if s2 == "" or s2.startswith("#") or s2.startswith("```") or s2.startswith("|") \
           or s2.startswith(">") or s2 == "---" or re.match(r"^\s*[-*+]\s+", lines[i]) \
           or re.match(r"^\s*\d+\.\s+", lines[i]):
            break
        buf.append(s2)
        i += 1
    if buf:
        out.append(f"<p>{render_inline(' '.join(buf))}</p>")


body = "\n".join(out)

m_title = re.search(r"(?m)^#\s+(.+)$", text)
TITLE = re.sub(r"\*\*|\*|`", "", m_title.group(1)).strip() if m_title else "STM32 双轮自平衡车：控制理论与排障实战讲义"

CSS = """
@page { size: A4; margin: 18mm 16mm 20mm 16mm; }
* { box-sizing: border-box; }
body {
  font-family: "Microsoft YaHei", "SimSun", sans-serif;
  font-size: 10.5pt; line-height: 1.72; color: #1a1a1a;
  margin: 0; padding: 0;
  -webkit-print-color-adjust: exact; print-color-adjust: exact;
}
/* ---------- 标题 ---------- */
h1 {
  font-size: 22pt; line-height: 1.35; margin: 0 0 4mm 0; padding-bottom: 3mm;
  border-bottom: 2.5pt solid #1f4e79; color: #1f4e79; text-align: center;
  page-break-after: avoid;
}
h2 {
  font-size: 15pt; margin: 9mm 0 3mm 0; padding: 2mm 0 2mm 3.5mm;
  border-left: 4pt solid #1f4e79; background: #eef3f9; color: #16395a;
  page-break-after: avoid; page-break-inside: avoid;
}
h3 {
  font-size: 12.5pt; margin: 6mm 0 2mm 0; color: #1f4e79;
  page-break-after: avoid;
}
h4 {
  font-size: 11pt; margin: 4mm 0 1.5mm 0; color: #2d5f8b;
  page-break-after: avoid;
}
/* ---------- 段落 ---------- */
p { margin: 0 0 2.2mm 0; text-align: justify; }
strong { color: #0d2b45; font-weight: 600; }
em { color: #444; }
a { color: #1f6feb; text-decoration: none; word-break: break-all; }
hr.sep { border: 0; border-top: 1pt dashed #b8c4d0; margin: 6mm 0; }
/* ---------- 行内代码 ---------- */
code {
  font-family: Consolas, "Cascadia Mono", monospace;
  font-size: 9pt; background: #f2f4f7; color: #b5312a;
  padding: 0.4mm 1.2mm; border-radius: 1mm; border: 0.4pt solid #e1e5ea;
  word-break: break-word;
}
/* ---------- 代码块 ---------- */
pre.code {
  font-family: Consolas, "Cascadia Mono", monospace;
  font-size: 8.2pt; line-height: 1.5;
  background: #f7f9fb; border: 0.6pt solid #d6dee6; border-left: 3pt solid #6b8fb5;
  border-radius: 1.2mm; padding: 2.5mm 3mm; margin: 2.5mm 0 3.5mm 0;
  white-space: pre-wrap; word-break: break-all;
  page-break-inside: avoid;
}
pre.code code {
  background: none; border: 0; padding: 0; color: #1c1c1c; font-size: inherit;
}
/* ---------- 表格 ---------- */
table {
  border-collapse: collapse; width: 100%; margin: 2.5mm 0 4mm 0;
  font-size: 9pt; page-break-inside: avoid;
}
th, td {
  border: 0.6pt solid #c8d2dc; padding: 1.6mm 2mm;
  text-align: left; vertical-align: top;
}
th {
  background: #dce6f1; color: #16395a; font-weight: 600;
  border-bottom: 1.2pt solid #1f4e79;
}
tbody tr:nth-child(even) { background: #f7f9fb; }
/* ---------- 引用块 ---------- */
blockquote {
  margin: 3mm 0; padding: 2.5mm 3.5mm;
  background: #fffaf0; border-left: 3.5pt solid #d9a441;
  border-radius: 1mm; font-size: 9.8pt; color: #3a3a3a;
  page-break-inside: avoid;
}
blockquote p { margin: 0 0 1.5mm 0; }
blockquote p:last-child { margin-bottom: 0; }
blockquote code { background: #fdf4e3; }
/* ---------- 列表 ---------- */
ul, ol { margin: 1.5mm 0 3mm 0; padding-left: 6mm; }
li { margin: 0.8mm 0; text-align: justify; }
"""

doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<title>{TITLE}</title>
<style>{CSS}</style>
</head>
<body>
{body}
</body>
</html>
"""

OUT.write_text(doc, encoding="utf-8")

# ---- 遗漏语法自检 ----
problems = []
if re.search(r"(?m)^\s*\*\s+", text):
    pass
plain = re.sub(r"^```.*?^```", "", text, flags=re.S | re.M)
plain = re.sub(r"`[^`]+`", "", plain)
if "**" in plain:
    for ln_no, ln in enumerate(plain.split("\n"), 1):
        if "**" in ln:
            problems.append(f"残留 ** : {ln[:80]}")
print(f"HTML written: {OUT}  ({len(doc)} chars)")
print("SELF-CHECK:", "clean" if not problems else len(problems))
if problems:
    for p in problems[:10]:
        print("  -", p.encode("ascii", "replace").decode("ascii"))
