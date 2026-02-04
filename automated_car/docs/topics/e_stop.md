# Topic: /e_stop

- Type: `std_msgs/msg/Bool`
- Publisher(s): UI / safety switch (planned)
- Subscriber(s): `safety_gate`

## Semantics
Emergency stop.
- `data=true`: force output speed to 0 (and optionally steering to 0)
- `data=false`: normal operation
