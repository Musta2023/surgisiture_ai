# NVIDIA Spark Vision AI FastAPI Inference Adapter (`spark-20d1`)

**Deployment Host**: NVIDIA Spark (`100.75.244.79`) ONLY — NEVER run the Vision AI model locally on the Jetson Nano.

## 1. Phase D Audit Checklist on NVIDIA Spark (`spark-20d1`)

Before deploying this adapter, inspect the existing Vision AI application directly on `spark-20d1`:

```bash
# 1. Check running web/inference services & listening ports
ss -tlnp

# 2. Locate the Vision AI project, model checkpoint, and existing API routes
find ~ -maxdepth 4 \( -iname '*.pt' -o -iname '*.pth' -o -iname '*.ckpt' -o -iname '*.onnx' -o -iname '*app*.py' -o -iname '*infer*.py' \)

# 3. Check if an existing inference endpoint already exists (reuse it first!)
curl -s http://127.0.0.1:<PORT>/openapi.json | jq '.paths | keys'
```

Document:
- Model architecture, checkpoint format (`.pt`/`.pth`), and version
- Original preprocessing (resize, normalization, RGB vs BGR) and post-processing (contours, entry/exit extraction)
- Camera source (does Spark receive images remotely from Jetson Logitech C920, or directly from a phone camera?)
- Existing HTTP/WS routes and authentication

If an existing machine-to-machine inference API already exists, configure `SPARK_BASE_URL` and `SPARK_PREDICT_PATH` in `remote_vision.yaml` to reuse it directly.

## 2. Running the Lightweight Adapter Side-by-Side (If No M2M API Exists)

1. Implement a small wrapper module (e.g., `surgisuture_spark_backend.py`) importing the team's existing model loader and inference pipeline **without retraining or exporting to ONNX**:
   ```python
   from spark_inference_server import RawModelPrediction, SparkModelBackend
   from inference_schemas import SparkModelInfoResponse, PixelSuturePair, PixelCoord

   class ExistingSparkModelBackend:
       def load(self) -> None:
           # Load existing trained PyTorch checkpoint onto CUDA ONCE
           ...
       def is_loaded(self) -> bool:
           return self._model is not None
       def device_name(self) -> str:
           return "cuda:0"
       def model_info(self) -> SparkModelInfoResponse:
           return SparkModelInfoResponse(
               model_name="...", model_version="...",
               architecture="...", checkpoint_format="pt",
               supports_confidence=True, camera_source_mode="remote_client",
           )
       def infer(self, bgr_image) -> RawModelPrediction:
           # Call existing preprocessing -> forward() -> postprocessing
           ...

   def create_backend() -> SparkModelBackend:
       return ExistingSparkModelBackend()
   ```
2. Launch bound strictly to Spark's Tailscale interface (`100.75.244.79`, port `8100`):
   ```bash
   export SPARK_MODEL_MODULE=surgisuture_spark_backend:create_backend
   export SPARK_BIND_HOST=100.75.244.79
   export SPARK_BIND_PORT=8100
   export SPARK_API_TOKEN=<shared-secret>
   export SPARK_MAX_CONCURRENCY=1
   python3 spark_inference_server.py
   ```
3. Verify from Jetson Nano over Tailscale:
   ```bash
   curl -s http://100.75.244.79:8100/health | jq .
   curl -s http://100.75.244.79:8100/model/info | jq .
   ```
