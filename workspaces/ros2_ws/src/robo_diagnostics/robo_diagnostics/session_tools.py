"""Ferramentas simples para ler e compactar as sessoes de teste."""

import argparse
import tarfile
from pathlib import Path
from typing import Optional


DEFAULT_ROOT = Path.home() / "robo_testes"


def _latest_session(root: Path) -> Optional[Path]:
    if not root.is_dir():
        return None
    sessions = [path for path in root.iterdir() if path.is_dir()]
    return max(sessions, key=lambda path: path.stat().st_mtime, default=None)


def _resolve_session(value: Optional[str], root: Path) -> Path:
    if value:
        candidate = Path(value).expanduser().resolve()
        if not candidate.is_dir():
            candidate = (root / value).resolve()
        if candidate.is_dir():
            return candidate
        raise SystemExit(f"Sessao nao encontrada: {value}")

    latest = _latest_session(root)
    if latest is None:
        raise SystemExit(f"Nenhuma sessao encontrada em {root}")
    return latest


def report_main() -> None:
    parser = argparse.ArgumentParser(
        description="Mostra o resumo da sessao de teste mais recente."
    )
    parser.add_argument("session", nargs="?", help="Diretorio ou nome da sessao")
    parser.add_argument("--root", default=str(DEFAULT_ROOT))
    args = parser.parse_args()

    root = Path(args.root).expanduser().resolve()
    session = _resolve_session(args.session, root)
    report = session / "resumo.txt"
    if not report.is_file():
        raise SystemExit(f"Resumo ainda nao existe: {report}")
    print(report.read_text(encoding="utf-8"), end="")


def pack_main() -> None:
    parser = argparse.ArgumentParser(
        description="Compacta uma sessao para compartilhar o diagnostico."
    )
    parser.add_argument("session", nargs="?", help="Diretorio ou nome da sessao")
    parser.add_argument("--root", default=str(DEFAULT_ROOT))
    parser.add_argument(
        "--include-bag",
        action="store_true",
        help="Inclui o rosbag, que pode tornar o arquivo muito grande.",
    )
    args = parser.parse_args()

    root = Path(args.root).expanduser().resolve()
    session = _resolve_session(args.session, root)
    suffix = "_com_bag" if args.include_bag else "_diagnostico"
    output = root / f"{session.name}{suffix}.tar.gz"

    with tarfile.open(output, "w:gz") as archive:
        for path in sorted(session.rglob("*")):
            if not args.include_bag and "bag" in path.relative_to(session).parts:
                continue
            archive.add(
                path,
                arcname=Path(session.name) / path.relative_to(session),
                recursive=False,
            )

    print(f"Arquivo criado: {output}")
