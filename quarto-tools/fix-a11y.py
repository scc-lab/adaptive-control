#!/usr/bin/env python3
"""Quarto post-render accessibility fixes for static HTML output."""

import html
import os
import re
from pathlib import Path


def _add_class(attrs: str, cls: str) -> str:
    m = re.search(r'\bclass=(["\'])(.*?)\1', attrs, flags=re.S)
    if m:
        classes = m.group(2).split()
        if cls not in classes:
            classes.append(cls)
        new_cls = f'class="{ " ".join(classes) }"'
        return attrs[: m.start()] + new_cls + attrs[m.end() :]
    return f'{attrs} class="{cls}"'


def fix_toc_heading(content: str) -> str:
    """Replace <h2 id="toc-title">...</h2> with <div id="toc-title" class="h2">...</div>."""
    pattern = re.compile(
        r'<h2\b([^>]*\bid=["\']toc-title["\'][^>]*)>(.*?)</h2>',
        flags=re.I | re.S,
    )

    def repl(match: re.Match) -> str:
        attrs = _add_class(match.group(1), "h2")
        return f"<div{attrs}>{match.group(2)}</div>"

    return pattern.sub(repl, content)


def fix_pagination_links(content: str) -> str:
    """Ensure bottom pagination links have aria-label matching visible text and hide decorative icons."""
    block_pattern = re.compile(
        r'(<div\b[^>]*\bclass=["\'][^"\']*\bnav-page-(previous|next)\b[^"\']*["\'][^>]*>)(.*?)(</div>)',
        flags=re.I | re.S,
    )
    anchor_pattern = re.compile(r'(<a\b)([^>]*)(>)(.*?)(</a>)', flags=re.I | re.S)
    text_pattern = re.compile(
        r'<span\b[^>]*\bclass=["\'][^"\']*\bnav-page-text\b[^"\']*["\'][^>]*>(.*?)</span>\s*(?=</a>|<i\b)',
        flags=re.I | re.S,
    )
    icon_pattern = re.compile(r'<i\b([^>]*\bclass=["\'][^"\']*\bbi\b[^"\']*["\'][^>]*)>', flags=re.I | re.S)

    def fix_block(bm: re.Match) -> str:
        open_div, direction, inner, close_div = bm.groups()
        prefix = "Previous" if direction.lower() == "previous" else "Next"

        def fix_anchor(am: re.Match) -> str:
            a_open, a_attrs, a_gt, a_body, a_close = am.groups()

            # Mark decorative bootstrap icons aria-hidden="true"
            def hide_icon(im: re.Match) -> str:
                iattrs = im.group(1)
                if re.search(r'\baria-hidden=', iattrs, flags=re.I):
                    return im.group(0)
                return f'<i{iattrs} aria-hidden="true">'

            a_body = icon_pattern.sub(hide_icon, a_body)

            # Extract full visible text (including chapter number) from nav-page-text
            tm = text_pattern.search(a_body)
            raw_text = tm.group(1) if tm else a_body
            plain = html.unescape(re.sub(r"<[^>]+>", "", raw_text))
            plain = re.sub(r"\s+", " ", plain).strip()

            if plain:
                label = html.escape(f"{prefix}: {plain}", quote=True)
                if re.search(r'\baria-label=(["\']).*?\1', a_attrs, flags=re.I | re.S):
                    a_attrs = re.sub(
                        r'\baria-label=(["\']).*?\1',
                        f'aria-label="{label}"',
                        a_attrs,
                        count=1,
                        flags=re.I | re.S,
                    )
                else:
                    a_attrs = f'{a_attrs} aria-label="{label}"'
            else:
                a_attrs = re.sub(r'\s*\baria-label=(["\']).*?\1', "", a_attrs, flags=re.I | re.S)

            return f"{a_open}{a_attrs}{a_gt}{a_body}{a_close}"

        inner = anchor_pattern.sub(fix_anchor, inner, count=1)
        return f"{open_div}{inner}{close_div}"

    return block_pattern.sub(fix_block, content)


def process_html_file(path: Path) -> bool:
    original = path.read_text(encoding="utf-8")
    updated = fix_toc_heading(original)
    updated = fix_pagination_links(updated)
    if updated != original:
        path.write_text(updated, encoding="utf-8")
        return True
    return False


def main() -> None:
    out_dir = Path(os.environ.get("QUARTO_PROJECT_OUTPUT_DIR", "_book"))
    if not out_dir.exists():
        return
    changed = 0
    for html_file in sorted(out_dir.rglob("*.html")):
        if process_html_file(html_file):
            changed += 1
    print(f"fix-a11y.py: updated {changed} HTML file(s) in {out_dir}")


if __name__ == "__main__":
    main()
