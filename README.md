- MyRouteCalculator を作成
```bash
$ aws location create-route-calculator \
    --calculator-name "MyRouteCalculator" \
    --data-source "Esri" \
    --region ap-northeast-1
```
will response this:
{
    "CalculatorName": "MyRouteCalculator",
    "CalculatorArn": "arn:aws:geo:ap-northeast-1:390902696236:route-calculator/MyRouteCalculator",
    "CreateTime": "2025-02-24T05:32:19.792000+00:00"
}

```