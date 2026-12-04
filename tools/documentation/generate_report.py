#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (C) 2026 Spaceflight Dynamics Framework contributors
"""Generate a reviewable SDF PDF from a Markdown specification."""
import argparse
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "documentation/templates/sdf-verification.tex"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--document-id")
    parser.add_argument("--title")
    parser.add_argument("--issue")
    parser.add_argument("--revision")
    parser.add_argument("--status", help="Explicit review/result label; never inferred")
    parser.add_argument("--project-label", default="SDF Light")
    parser.add_argument("--summary-new-page", action="store_true", help="Start Verification Summary on a new page")
    parser.add_argument("--force", action="store_true", help="Replace existing output after successful build")
    args = parser.parse_args()
    for tool in ("pandoc", "xelatex"):
        if not shutil.which(tool):
            parser.error(f"Missing executable: {tool}")
    source = args.source.resolve()
    if not source.is_file():
        parser.error(f"Source not found: {source}")
    text = source.read_text(encoding="utf-8-sig")
    # The existing SDF specifications have an H1 title, no required YAML.
    match = re.match(r"\s*#\s+([^\n]+)\n", text)
    if not match:
        parser.error("Expected a leading H1: # VER-XXX-NNN — Title")
    heading = match.group(1).strip()
    parts = re.split(r"\s+[—–-]\s+", heading, maxsplit=1)
    doc_id = args.document_id or (parts[0] if len(parts) == 2 else None)
    title = args.title or (parts[1] if len(parts) == 2 else heading)
    if not doc_id or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", doc_id):
        parser.error("Supply a valid --document-id")
    output = (args.output or source.with_name(f"{doc_id}_Verification_Report.pdf")).resolve()
    if output.suffix.lower() != ".pdf":
        parser.error("Output must be a PDF")
    if output.exists() and not args.force:
        parser.error(f"Output exists: {output}; use --force or --output")
    # Presentation-only changes: preserve code fences and math delimiters.
    body = text[match.end():]
    lines = []
    fence = None
    for line in body.splitlines():
        marker = re.match(r"^\s*(`{3,}|~{3,})", line)
        if marker:
            token = marker.group(1)
            if fence is None:
                fence = token
            elif token[0] == fence[0] and len(token) >= len(fence):
                fence = None
            lines.append(line)
            continue
        if fence is None:
            if line.strip() == "---":
                continue
            # Pipe tables cannot contain literal math pipes unescaped.
            if line.lstrip().startswith("|"):
                line = re.sub(r"\\\((.*?)\\\)", lambda m: r"\(" + m[1].replace(r"\|", r"\Vert ").replace("|", r"\vert ") + r"\)", line)
            if args.summary_new_page and line == "# Verification Summary":
                lines.extend([r"\clearpage", ""])
            if line == "## Objective":
                line = "# Objective"
        lines.append(line)
    metadata = {"document-id": doc_id, "title": title, "project-label": args.project_label,
                "issue": args.issue, "revision": args.revision, "status": args.status}
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="sdf-report-") as temp:
        work = Path(temp)
        md = work / "report.md"
        md.write_text("\n".join(lines) + "\n", encoding="utf-8")
        tex = work / "report.tex"
        cmd = ["pandoc", str(md), "--from=markdown+tex_math_single_backslash",
               "--to=latex", "--standalone", "--no-highlight", "--template", str(TEMPLATE),
               "--lua-filter", str(TEMPLATE.with_name("sdf-inline-code.lua")),
               "--resource-path", str(source.parent), "-o", str(tex)]
        for key, value in metadata.items():
            if value is not None:
                cmd += ["--metadata", f"{key}={value}"]
        subprocess.run(cmd, check=True, cwd=source.parent)
        env = os.environ.copy()
        env["TEXINPUTS"] = str(source.parent) + os.pathsep + env.get("TEXINPUTS", "")
        for _ in range(3):
            result = subprocess.run(["xelatex", "-no-shell-escape", "-halt-on-error",
                                     "-interaction=nonstopmode", str(tex)], cwd=work, env=env,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if result.returncode:
                raise SystemExit(result.stdout)
        log = (work / "report.log").read_text(errors="replace")
        warnings = [line for line in log.splitlines() if "Overfull" in line or "Missing character" in line]
        for warning in warnings:
            print("Review warning:", warning)
        shutil.copyfile(work / "report.pdf", output)
    print(f"Generated: {output}")
    print("Review the PDF before publication; generation is not verification evidence.")


if __name__ == "__main__":
    main()
