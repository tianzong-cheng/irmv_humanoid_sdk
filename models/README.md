# Local policy models

Put operator-supplied locomotion policies here. Everything in this directory
except this README is ignored by Git: the ONNX file is deployment data, not
source.

`application.policy.model_path` resolves relative to the run document that
declares it (and may also be absolute). For the review Real configuration,
`config/irmv_lower/run.json` names:

```json
"application": {
  "policy": {
    "model_path": "../../models/walk_261012_3k.onnx"
  }
}
```

So place the exported model at `models/walk_261012_3k.onnx`, or change that
path to the file you actually provision. The model must carry the
`irmv.deployment` metadata contract; verify it with:

```sh
python3 tools/verify_policy.py candidate.onnx models/walk_261012_3k.onnx
```

The policy is never installed by CMake. A deployed Real or Sim installation
provisions the same file separately and points its own run document at it.
