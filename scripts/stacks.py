#!/usr/bin/env python3
"""Install pinned development workflows and load the four KarV2 review checks."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PRIMER = ROOT / ".agents/skills/karv2-stacks/SKILL.md"
# GitHub owner/repo, immutable revision, package subdirectory.
PINS = {
    "pstack": ("cursor/plugins", "3f7f415a493a0d5d42c8a178469f0146e8e7f6a1", "pstack"),
    "nstack": ("norbertgrzenkowicz/nstack", "a667d5cff86d320bc26e445d6eb488db6fe8fc22", "."),
    "bstack": ("broomva/bstack", "e0002d488ca4687e39e17579b3335d5ed3a9b8de", "."),
    "companions": ("broomva/skills", "19bee8d2604dbc5e85de43e37b64ccb698e583a9", "."),
    "gstack": ("garrytan/gstack", "4473f879229f05922d2ba0b6271b20a8e162ec5a", "."),
}
CHECKS = {
    "pstack": ("skills/blast-radius/SKILL.md", "## Don't trust your own writeup"),
    "nstack": ("skills/principle-fix-root-causes/SKILL.md", "# Fix Root Causes"),
    "bstack": ("references/primer-rules.md", "### P15 "),
    "gstack": ("review/gate-integrity.md", "Three levels, kept apart"),
}


def git(directory, *args):
    # Git hooks may export variables pointing at the outer project.
    env = {k: v for k, v in os.environ.items()
           if k not in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_COMMON_DIR")}
    env["GIT_TERMINAL_PROMPT"] = "0"
    return subprocess.check_output(
        ["git", "-c", "core.hooksPath=/dev/null", *args], cwd=directory,
        env=env, text=True, timeout=300).strip()


def verify(path, revision):
    if path.is_symlink() or not (path / ".git").is_dir():
        raise ValueError(f"Missing checkout at {path}")
    if git(path, "rev-parse", "HEAD") != revision:
        raise ValueError(f"Wrong revision at {path}")
    if git(path, "status", "--porcelain", "--untracked-files=all"):
        raise ValueError(f"Modified checkout at {path}. Preserve it before reinstalling.")


def install(cache):
    cache.mkdir(parents=True, exist_ok=True)
    for name, (repo, revision, _) in PINS.items():
        target = cache / name / revision
        target.parent.mkdir(exist_ok=True)
        if not target.exists():
            print(f"Installing {repo} at {revision}", file=sys.stderr, flush=True)
            with tempfile.TemporaryDirectory(dir=target.parent) as temp:
                stage = Path(temp) / "source"
                stage.mkdir()
                git(stage, "init", "-q")
                git(stage, "fetch", "-q", "--depth=1", "--no-tags",
                    f"https://github.com/{repo}.git", revision)
                git(stage, "checkout", "-q", "--detach", revision)
                verify(stage, revision)
                stage.rename(target)
        verify(target, revision)


def inventory(cache):
    dirs = {}
    for name, (_, revision, subdir) in PINS.items():
        checkout = cache / name / revision
        verify(checkout, revision)
        dirs[name] = checkout / subdir
    files = {}
    for name in ("pstack", "nstack"):
        files[name] = sorted(dirs[name].glob("skills/*/SKILL.md"))
    files["gstack"] = [dirs["gstack"] / "SKILL.md", *sorted(dirs["gstack"].glob("*/SKILL.md"))]
    manifest = dirs["bstack"] / ".agents/plugins/marketplace.json"
    plugin = next(p for p in json.loads(manifest.read_text())["plugins"] if p["name"] == "bstack-skills")
    files["bstack"] = [dirs["bstack"] / "SKILL.md", dirs["bstack"] / "bstack-upgrade/SKILL.md"]
    files["bstack"].extend(dirs["companions"] / "skills" / path / "SKILL.md"
                          for path in plugin["skills"] if path != "./governance/bstack")
    for name, paths in files.items():
        if not paths or any(not p.is_file() or not p.stat().st_size or
                            not p.resolve().is_relative_to(cache.resolve()) for p in paths):
            raise ValueError(f"Incomplete {name} skill installation")
    return dirs, files


def workflow(dirs):
    for name, (path, anchor) in CHECKS.items():
        source = dirs[name] / path
        text = source.read_text(encoding="utf-8")
        if anchor not in text:
            raise ValueError(f"Missing review section in {source}")
        section = text[text.index(anchor):].split("\n\n")
        print(f"\n[{name}] {source}\n" + "\n\n".join(section[:1 if name == "gstack" else 2]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["install", "check", "list", "begin", "finish"])
    parser.add_argument("--base", help="Review committed and working changes relative to this Git revision")
    args = parser.parse_args()
    cache = Path(git(ROOT, "rev-parse", "--absolute-git-dir")) / "karv2-stacks"
    if args.action in ("install", "begin"):
        install(cache)
    dirs, files = inventory(cache)
    for stack in CHECKS:
        print(f"{stack} {PINS[stack][1][:12]} · {len(files[stack])} skills")
        if args.action == "list":
            for path in files[stack]:
                print(path)
    if args.action != "list":
        workflow(dirs)
    if args.action in ("begin", "finish"):
        print(PRIMER.read_text())
        print(git(ROOT, "status", "--short", "--branch"))
    if args.action == "finish":
        base = git(ROOT, "rev-parse", "--verify", "--end-of-options", (args.base or "HEAD") + "^{commit}")
        print(git(ROOT, "diff", "--stat", base))
        git(ROOT, "diff", "--check", base)
        print("Review the listed changes and record actual test results. This check does not run hardware.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.SubprocessError, StopIteration) as error:
        sys.exit(f"Stack check failed: {error}")
