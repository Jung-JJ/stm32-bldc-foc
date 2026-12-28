"""포트와 시험 종류를 골라서 run_tests.py 실행"""
import sys
from run_tests import main
try:
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("First run INSTALL.bat (or py -m pip install -r requirements.txt).")
ports = list(list_ports.comports())
if not ports:
    raise SystemExit("No serial ports found. Check USB/ST-LINK VCP.")
for idx,p in enumerate(ports,1):
    print(f"{idx}. {p.device}: {p.description}")
try:
    i = int(input("Select ST-LINK Virtual COM Port number: "))
    if not 1 <= i <= len(ports): raise ValueError()
    print("1. Smoke +30 RPM once\n2. Speed 18 tests\n3. Position 6 tests\n4. Full 24 tests")
    j = int(input("Select test: "))
    if j not in (1,2,3,4): raise ValueError()
except (ValueError, KeyboardInterrupt, EOFError):
    raise SystemExit("Cancelled or invalid selection. No motion command sent.")
suite = ("smoke","speed","position","all")[j-1]
sys.argv = ["run_tests.py","--port",ports[i-1].device,"--suite",suite,
            "--repeats","1" if j==1 else "3","--arm"]
raise SystemExit(main())
