# Experiment results (180 tours)

| Budget (min) | Policy | n | On time | Value (mean ± SD) | Required stops | Late by (min, mean) | Replans | Planning ms (mean / max) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 15 | adaptive | 30 | 60% | 32.6 ± 3.9 | 100% | 1.48 | 8.8 | 24.6 / 130 |
| 15 | fixed | 30 | 37% | 32.5 ± 5.8 | 100% | 2.80 | 0.6 | 16.1 / 245 |
| 30 | adaptive | 30 | 80% | 59.2 ± 5.3 | 100% | 0.90 | 13.2 | 23.1 / 72 |
| 30 | fixed | 30 | 13% | 57.4 ± 9.9 | 100% | 4.28 | 0.6 | 11.1 / 41 |
| 45 | adaptive | 30 | 93% | 84.5 ± 3.4 | 100% | 0.08 | 13.5 | 23.2 / 50 |
| 45 | fixed | 30 | 53% | 81.1 ± 8.8 | 100% | 2.30 | 0.7 | 9.6 / 38 |

## Paired tests (adaptive vs fixed, same seeds)

| Budget (min) | Pairs | Only adaptive on time | Only fixed on time | McNemar p | Value diff (mean, 95% CI) | Wilcoxon z | Wilcoxon p |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 15 | 30 | 7 | 0 | 0.0156 | +0.13 [-1.15, +1.48] | 0.24 | 0.8116 |
| 30 | 30 | 20 | 0 | 0.0000 | +1.80 [-0.33, +4.33] | 0.49 | 0.6213 |
| 45 | 30 | 12 | 0 | 0.0005 | +3.35 [+1.17, +6.22] | 2.83 | 0.0046 |

Value counts only talks finished before the deadline; a full talk adds 50% of the stop value. On time = back at the entrance by the deadline.
