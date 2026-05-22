```

BenchmarkDotNet v0.15.8, Windows 11 (10.0.26200.8457/25H2/2025Update/HudsonValley2)
Intel Core i5-10500H CPU 2.50GHz, 1 CPU, 12 logical and 6 physical cores
.NET SDK 10.0.203
  [Host]     : .NET 10.0.7 (10.0.7, 10.0.726.21808), X64 RyuJIT x86-64-v3
  DefaultJob : .NET 10.0.7 (10.0.7, 10.0.726.21808), X64 RyuJIT x86-64-v3


```
| Method                | Mean       | Error    | StdDev   | Median     | Ratio | RatioSD | Alloc Ratio |
|---------------------- |-----------:|---------:|---------:|-----------:|------:|--------:|------------:|
| AnalyticalIntegration |   339.2 μs |  6.69 μs | 13.21 μs |   333.6 μs |  1.00 |    0.05 |          NA |
| NumericalIntegration  | 4,075.1 μs | 37.44 μs | 31.26 μs | 4,067.4 μs | 12.03 |    0.45 |          NA |
