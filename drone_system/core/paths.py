"""Resolução de diretórios base compatível com execução em código-fonte e executável PyInstaller."""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Union


def get_base_dir() -> Path:
    """Retorna a pasta do `.exe` quando empacotado (`sys.frozen`), ou a raiz do projeto."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent.parent


def resolve_app_path(path: Union[str, Path]) -> Path:
    """Resolve caminhos relativos a partir do diretório base da aplicação (`.exe` ou raiz)."""
    candidate = Path(path)
    if candidate.is_absolute():
        return candidate
    if getattr(sys, "frozen", False):
        return (get_base_dir() / candidate).resolve()
    if candidate.exists():
        return candidate.resolve()
    return (get_base_dir() / candidate).resolve()
