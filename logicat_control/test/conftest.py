# Test the sources in this checkout (not an installed copy), and let tests import the helpers next to them.
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
