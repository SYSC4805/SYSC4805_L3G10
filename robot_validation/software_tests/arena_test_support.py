from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

def check(name, assertions, sketch="Autonomous_Arena_Final"):
    source = ROOT / "robot_validation" / sketch / (sketch + ".ino")
    code = source.read_text()
    header = Path(__file__).with_name("arena_harness.h").read_text()
    prototypes = "enum State : int;\n" + "\n".join(
        m.group(1) + ";" for m in re.finditer(
            r"^(\w+(?: \w+)*\s+\w+\([^\n]*?\))\s*\{", code, re.M))
    code = code.replace("enum State {", "enum State : int {")
    with tempfile.TemporaryDirectory() as directory:
        cpp = Path(directory) / "test.cpp"
        exe = Path(directory) / "test"
        cpp.write_text(header + prototypes + "\n" + code + assertions)
        subprocess.run(["clang++", "-std=c++11", "-Wno-format", str(cpp), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=10)
    print("PASS: " + name + " (mocked hardware)")
