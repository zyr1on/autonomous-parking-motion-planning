Tüm sonuçlar Windows üzerinde saf Python ile yeniden üretilebilir:

```
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
python -m autopark.experiments run --all
python -m autopark.experiments figures
python -m autopark.report build
```

Deney koşuları sabit tohumlarla tanımlıdır (`src/autopark/experiments/definitions.py`). Her deney klasöründeki `meta.json`, koşunun yapıldığı kod sürümünü (git commit), tarihi ve platformu kaydeder. Süre ölçümleri tek bir makinede ve paralel işçilerle alınmıştır. Bu nedenle mutlak süreler donanıma bağlıdır; karşılaştırmalar göreli olarak yorumlanmalıdır.
