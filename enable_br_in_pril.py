"""Install a local launch hook without replacing an existing pril.py version."""
from pathlib import Path
import ast
import shutil

def install(path):
    source = path.read_bytes()
    marker = b"    win = RobotTwinApp()"
    if b"    install_br_monitor(win)" in source:
        return "Already installed"
    if source.count(marker) != 1 or b"def _on_runtime_mode_changed(" not in source:
        raise ValueError("Unexpected pril.py version. Use python br_connection.py instead.")
    newline = b"\r\n" if b"\r\n" in source else b"\n"
    target = source.replace(marker, newline.join([marker,
        b"    from br_connection import install as install_br_monitor",
        b"    install_br_monitor(win)"]))
    ast.parse(target)
    backup = path.with_suffix(".py.before_br")
    if backup.exists():
        raise FileExistsError(backup)
    shutil.copy2(path,backup)
    tmp=path.with_suffix(".py.br_tmp")
    with tmp.open("xb") as f:
        f.write(target)
    tmp.replace(path)
    return "Installed. Backup: " + str(backup)

if __name__ == "__main__":
    print(install(Path(__file__).resolve().with_name("pril.py")))
