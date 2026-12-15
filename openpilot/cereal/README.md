# What is cereal?

cereal is the messaging system for openpilot. It uses [msgq](https://github.com/commaai/msgq) as a pub/sub backend, and [Cap'n proto](https://capnproto.org/capnp-tool.html) for serialization of the structs.


## Messaging Spec

You'll find the message types in [log.capnp](log.capnp). It uses [Cap'n proto](https://capnproto.org/capnp-tool.html) and defines one struct called `Event`.

All `Events` have a `logMonoTime` and a `valid`. Then a big union defines the packet type.

### Best Practices

- **All fields must describe quantities in SI units**, unless otherwise specified in the field name.
- In the context of the message they are in, field names should be completely unambiguous.
- All values should be easy to plot and be human-readable with minimal parsing.

### Maintaining backwards-compatibility

When making changes to the messaging spec you want to maintain backwards-compatibility, such that old logs can
be parsed with a new version of cereal. Adding structs and adding members to structs is generally safe, most other
things are not. Read more details [here](https://capnproto.org/language.html).

### Custom forks

Forks of [openpilot](https://github.com/commaai/openpilot) might want to add things to the messaging
spec, however this could conflict with future changes made in mainline cereal/openpilot. Rebasing against mainline openpilot
then means breaking backwards-compatibility with all old logs of your fork. So we added reserved events in
[custom.capnp](custom.capnp) that we will leave empty in mainline cereal/openpilot. **If you only modify those, you can ensure your
fork will remain backwards-compatible with all versions of mainline openpilot and your fork.**

This example uses the unused `CustomReserved6` slot for steering information.
```diff
--- a/openpilot/cereal/custom.capnp
+++ b/openpilot/cereal/custom.capnp
@@
-struct CustomReserved6 @0xf98d843bfd7004a3 {
+struct SteeringInfo @0xf98d843bfd7004a3 {
+  active @0 :Bool;
+  steeringAngleDeg @1 :Float32;
+  steeringRateDeg @2 :Float32;
+  steeringAccelDeg @3 :Float32;
 }
--- a/openpilot/cereal/log.capnp
+++ b/openpilot/cereal/log.capnp
@@
-    customReserved6 @113 :Custom.CustomReserved6;
+    steeringInfo @113 :Custom.SteeringInfo;
```

## CCNC display messages

Current publishers and subscribers use `ccncMap` at Event ordinal 156 and
`ccncVision` at ordinal 157. The payload layout matches the former CCNC
encoders. Upgrade both ends together.

Earlier local CCNC recordings used ordinals 110 and 111 for these payloads.
The current schema assigns those ordinals to upstream `nooInput` and `nooAux`.
For older CCNC logs, identify the recording's software revision and use the
CCNC decoder from that revision. The ordinal alone cannot identify which
payload was recorded.

---

Example
---
```python
import cereal.messaging as messaging

# in subscriber
sm = messaging.SubMaster(['sensorEvents'])
while 1:
  sm.update()
  print(sm['sensorEvents'])

```

```python
# in publisher
pm = messaging.PubMaster(['sensorEvents'])
dat = messaging.new_message('sensorEvents', size=1)
dat.sensorEvents[0] = {"gyro": {"v": [0.1, -0.1, 0.1]}}
pm.send('sensorEvents', dat)
```
