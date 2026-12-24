# Prints one pooled steering summary for the web host. The exporter owns every check on the study files.
import json
import os

# Libraries may print. Keep the result pipe for this script.
output = os.fdopen(os.dup(1), 'w', encoding='utf-8')
os.dup2(2, 1)

from openpilot.selfdrive.modeld.steering_research import ROOT
from openpilot.selfdrive.modeld.steering_summary import export_summary

json.dump(export_summary(ROOT), output, allow_nan=False)
output.flush()
