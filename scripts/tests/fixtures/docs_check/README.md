# docs_check fixtures

`quickstart-steps-2-3.log`: blocks 3 and 4 (Quickstart steps 2 and 3) of a real
`scripts/docs_check.py` session log, recorded 2026-12-01 in the dev container with
(`$LOGS` is the run's log directory)

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=91 -e ENTRYPOINT_SKIP_BUILD=1 dev \
  python3 scripts/docs_check.py --pages getting-started/index.md
awk '/@@doccheck-404211ee40 BEGIN 3$/{f=1} f{print} /@@doccheck-404211ee40 TIME 4 /{exit}' \
  "$LOGS/getting-started__index/session.log" \
  | grep -v 'All log files can be found below' > quickstart-steps-2-3.log
```

In it the plain launch printed `Subscriber node started.` after `Publisher node
started.`, and the rcllf launch bound the timer before the subscription.

The `grep -v` drops the two launch log-path lines, which name the host.
