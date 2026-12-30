"""RB-FW-016: actual MCU parser/decoder/status, finite RX, ASan and UBSan."""
import subprocess
import sys

subprocess.run([sys.executable, 'tests/full_brew_simulation.py', '--real-valve',
                '--sanitize', '--serial-qualification'], check=True)
