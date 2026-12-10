# template_base fixtures

Recorded, not hand-written. The `tb_echo` and `tb_scaled` entries of the
`system.json` that `colcon lf-analyze` wrote for `packages/src/fixtures/template_base_fixture`,
cut to the fields `test_template_base_clang.py` compares. Captured
in the dev container with:

```bash
cd packages
colcon build --symlink-install --packages-select template_base_fixture \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon lf-analyze --package template_base_fixture
python3 -c 'import json; F=["class_name","base_class","base_classes_merged","template_base_endpoints","publishers","subscribers","timers","callbacks"]
for launch, node in (("tb_inherit","tb_echo"),("tb_scaled","tb_scaled")):
    e=json.load(open(f"lf-analysis/template_base_fixture/{launch}/system.json"))["nodes"][node]
    json.dump({k:e[k] for k in F}, open(f"../tools/colcon_lf/tests/fixtures/template_base/{node}_node.json","w"), indent=2, sort_keys=True)'
```
