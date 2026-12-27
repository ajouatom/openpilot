# Prints the link that the device's own pairing screen shows as a QR code. The token
# is signed by the device's code with its own key, which never leaves this process.
import os
import sys

# Libraries may print. Keep the result pipe for this script.
output = os.fdopen(os.dup(1), 'w', encoding='utf-8')
os.dup2(2, 1)

from openpilot.common.api import Api

output.write(f"https://connect.comma.ai/?pair={Api(sys.argv[1]).get_token({'pair': True})}")
output.flush()
