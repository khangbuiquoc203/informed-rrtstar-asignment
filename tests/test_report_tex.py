"""The LaTeX report and the slides quote numbers only through generated files: check that every
generated file is what its builder writes from the committed CSVs, and that the sources use the
macros safely.
"""

from __future__ import annotations

import re
import sys

import pytest

from sbp.config import LATEX_DIR, ROOT

sys.path.insert(0, str(ROOT / "scripts"))
import ablation_delta  # noqa: E402
import ablation_gamma  # noqa: E402
import build_ablation_sampling_summary as a3  # noqa: E402
import build_experiments_summary as exp  # noqa: E402
import build_fcit_lite_summary as fcit  # noqa: E402
import build_informed_probability_summary as prob  # noqa: E402
import build_kdtree_summary as kd  # noqa: E402
import build_profiling_summary as prof  # noqa: E402
import scaling  # noqa: E402

BUILDERS = {ablation_delta: ["ablation_delta_macros"], ablation_gamma: ["ablation_gamma_macros"],
            scaling: ["scaling_macros"], a3: ["tabA3_sampling", "ablation_sampling_macros"],
            exp: ["tab2_main", "tab3_quality", "tab4_paper", "exp_macros"],
            fcit: ["tabE2_fcit", "tabE3_fcit_rrtstar", "fcit_macros"], prob: ["prob_macros"],
            kd: ["kdtree_macros"], prof: ["tabE1_profile", "profile_macros"]}
SECTIONS = sorted((LATEX_DIR / "sections").glob("*.tex"))
SLIDES = sorted((LATEX_DIR / "slides" / "Contents").glob("*.tex"))
SOURCES = [*SECTIONS, *SLIDES]
MACRO_FILES = sorted((LATEX_DIR / "tables").glob("*_macros.tex"))


def _macros() -> dict[str, str]:
    out: dict[str, str] = {}
    for f in MACRO_FILES:
        for name, value in re.findall(r"\\newcommand\{\\(\w+)\}\{(.*)\}", f.read_text(encoding="utf-8")):
            assert name not in out, f"\\{name} defined twice"
            out[name] = value
    return out


@pytest.mark.parametrize("module", BUILDERS, ids=lambda m: m.__name__)
def test_generated_latex_matches_the_committed_csvs(module, tmp_path):
    module.write_tex(tmp_path)
    assert sorted(f.stem for f in tmp_path.glob("*.tex")) == sorted(BUILDERS[module])
    for f in tmp_path.glob("*.tex"):
        committed = LATEX_DIR / "tables" / f.name
        assert f.read_text(encoding="utf-8") == committed.read_text(encoding="utf-8"), \
            f"{committed.name} is stale: rerun {module.__name__}"


def test_every_generated_file_is_covered_and_loaded():
    files = {f.stem for f in (LATEX_DIR / "tables").glob("*.tex")}
    assert files == {name for names in BUILDERS.values() for name in names}
    tex = "\n".join(f.read_text(encoding="utf-8") for f in [LATEX_DIR / "main.tex", *SECTIONS])
    for name in files:
        assert f"\\input{{tables/{name}}}" in tex, f"{name}.tex is not \\input anywhere"


def test_sources_use_only_defined_macros():
    """Every generated macro has a capital letter in its name; so do only a few LaTeX commands."""
    macros = _macros()
    assert all(re.search("[A-Z]", name) for name in macros)
    latex = {"Bigl", "Bigr", "Comment", "EndFor", "EndIf", "EndWhile", "ForAll", "Gamma", "Huge", "If", "LaTeX",
             "Large", "Repeat", "Require", "Return", "Rightarrow", "Sigma", "State", "Theta", "Until", "While", "lVert",
             "rVert"}
    unknown = [f"{f.name}: \\{name}" for f in SOURCES
               for name in re.findall(r"\\([A-Za-z]*[A-Z][A-Za-z]*)", f.read_text(encoding="utf-8"))
               if name not in latex and name not in macros]
    assert not unknown, unknown


def test_no_macro_swallows_the_space_after_it():
    """``\\Runs lần`` prints ``30lần``: a macro followed by a space needs ``{}`` or ``\\ ``.
    At the end of a table cell (before ``&`` or ``\\\\``) the lost space does not matter."""
    names = "|".join(sorted(_macros(), key=len, reverse=True))
    bad = [f"{f.name}:{i}: {m.group(0)!r}"
           for f in SOURCES for i, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1)
           for m in re.finditer(rf"\\(?:{names})(?![A-Za-z])\s+(?!&|\\\\)\S", line)]
    assert not bad, bad


def test_no_macro_with_its_own_dollars_is_used_inside_math():
    """``$p = \\GPx$`` with ``\\GPx`` = ``$4 \\cdot 10^{-9}$`` closes the math early: "Missing $"."""
    own = {name for name, value in _macros().items() if "$" in value}
    assert own
    bad = []
    for f in SOURCES:
        text = re.sub(r"(?<!\\)%.*", "", f.read_text(encoding="utf-8"))
        for m in re.finditer(r"(?<!\\)\$(?:[^$\\]|\\.)*\$|\\\[.*?\\\]", text, flags=re.S):
            bad += [f"{f.name}: {m.group(0)!r}" for name in re.findall(r"\\([A-Za-z]+)", m.group(0))
                    if name in own]
    assert not bad, bad


def test_slides_load_every_macro_file():
    """The slides are not compiled in CI, so a macro file missing from their preamble would show late."""
    main = (LATEX_DIR / "slides" / "main.tex").read_text(encoding="utf-8")
    for f in MACRO_FILES:
        assert f"\\input{{\\TableDir/{f.stem}}}" in main, f"slides/main.tex does not load {f.stem}"


def test_every_slide_figure_exists():
    folders = [LATEX_DIR / "slides" / "Images", LATEX_DIR / "figures"]
    files = [f for g in SLIDES for f in re.findall(r"\\includegraphics\[[^\]]*\]\{([^}]+)\}",
                                                  g.read_text(encoding="utf-8"))]
    assert files
    missing = [f for f in files if not any((d / f).is_file() for d in folders)]
    assert not missing, missing


def test_overtake_is_the_first_time_after_the_last_crossing():
    def curves(informed):
        rs = [2.0, 1.5, 1.4, 1.3]
        return [{"instance": "I", "label": lab, "x": x, "median": v}
                for lab, vs in (("RRTstar", rs), ("InformedRRTstar", informed))
                for x, v in zip((0.1, 0.2, 0.4, 0.8), vs)]

    assert exp.overtake(curves([1.9, 1.6, 1.3, 1.2]), "I") == 0.4      # ahead, behind, ahead
    assert exp.overtake(curves([1.9, 1.4, 1.3, 1.2]), "I") == 0.1      # always ahead
    assert exp.overtake(curves([float("inf"), 1.4, 1.3, 1.2]), "I") == 0.2   # no solution yet


def test_report_paragraphs_are_unnumbered():
    """Paragraphs are run-in lead-ins, never 4-level numbered headings (e.g. 1.0.0.1)."""
    main = (LATEX_DIR / "main.tex").read_text(encoding="utf-8")
    depths = [int(d) for d in re.findall(r"\\setcounter\{secnumdepth\}\{(\d+)\}", main)]
    assert depths and max(depths) <= 3, depths
    bad = [f"{f.name}:{i}: {line.strip()}"
           for f in SECTIONS
           for i, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1)
           if re.search(r"\\(?:sub)?paragraph\{", re.sub(r"(?<!\\)%.*", "", line))]
    assert not bad, bad
