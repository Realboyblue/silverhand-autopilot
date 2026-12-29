"""Run synthetic cases, Lua callbacks, and the pad protocol without live devices."""
from pathlib import Path
import sys
import unittest

root = Path(__file__).resolve().parent
folders = [root / 'solo', root / 'independent']
sys.path[:0] = map(str, folders)
if __name__ == '__main__':
    suite = unittest.TestSuite(unittest.TestLoader().discover(str(path), 'test_*.py') for path in folders)
    result = unittest.TextTestRunner(verbosity=2 if '-v' in sys.argv else 1).run(suite)
    sys.exit(not result.wasSuccessful())
