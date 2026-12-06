from pathlib import Path
import shutil
import subprocess
from IPython.display import display


class VectorFigure:
    """Provides vector data to Jupyter for both HTML (SVG) and LaTeX/PDF."""

    def __init__(self, pdf_path: Path, svg_path: Path):
        self.pdf_data = pdf_path.read_bytes()
        self.svg_data = svg_path.read_text(encoding="utf-8")

    def _repr_mimebundle_(self, include=None, exclude=None):
        return {
            "application/pdf": self.pdf_data,
            "image/svg+xml": self.svg_data,
        }


def render_tikz(code: str, name: str, preamble: str = ""):
    """Compile TikZ code on the fly to standalone vector PDF and SVG."""
    latex = shutil.which("lualatex")
    svg_converter = shutil.which("pdftocairo")

    if not latex:
        raise RuntimeError("lualatex is required on PATH to compile TikZ.")
    if not svg_converter:
        raise RuntimeError("pdftocairo (poppler-utils) is required on PATH to generate SVG.")

    build = (Path(".tikz-build") / name).resolve()
    build.mkdir(parents=True, exist_ok=True)

    tex_source = (
        "\\documentclass[tikz,border=5pt]{standalone}\n"
        "\\usepackage{amsmath,amssymb}\n"
        f"{preamble}\n"
        "\\begin{document}\n"
        f"{code}\n"
        "\\end{document}\n"
    )

    tex_file = build / f"{name}.tex"
    pdf_file = build / f"{name}.pdf"
    svg_file = build / f"{name}.svg"

    tex_file.write_text(tex_source, encoding="utf-8")

    compile_proc = subprocess.run(
        [latex, "-interaction=nonstopmode", "-halt-on-error", tex_file.name],
        cwd=build,
        capture_output=True,
        text=True,
    )
    if compile_proc.returncode != 0:
        raise RuntimeError(
            f"TikZ compilation failed for '{name}':\n"
            + compile_proc.stdout[-4000:]
            + compile_proc.stderr
        )

    convert_proc = subprocess.run(
        [svg_converter, "-svg", str(pdf_file), str(svg_file)],
        capture_output=True,
        text=True,
    )
    if convert_proc.returncode != 0:
        raise RuntimeError(f"SVG conversion failed for '{name}':\n" + convert_proc.stderr)

    display(VectorFigure(pdf_file, svg_file))