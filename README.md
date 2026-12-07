# Transformer 기반 다중 로봇 WAAM 작업 계획

WAAM(Wire Arc Additive Manufacturing)은 와이어를 아크로 용융해 층별로 쌓는 금속 적층 제조 방식입니다. 이 프로젝트는 고정된 3로봇 셀에서 STL 형상을 적층하기 전에, 각 경로 조각을 어느 로봇이 맡고 언제 실행할지 계획합니다. 형상마다 성능이 좋은 할당 규칙이 다르다는 점에 착안해, 규칙별 계획에서 얻은 할당 결과를 하나의 Transformer로 학습했습니다.

## 알고리즘

1. **적층 경로 생성** — 공정 설정의 층 높이로 STL을 슬라이싱하고, 각 단면에서 비드 중심선을 생성합니다. 중심선을 최대 120 mm 길이의 작업 조각으로 나눕니다.
2. **학습 레이블 생성** — 형상마다 로봇과의 거리(`Distance`), 거리와 누적 작업량(`Balance`), 로봇별 작업 구역에 속한 경로 길이(`Zone`)를 기준으로 각각 전체 궤적을 만듭니다. 검증을 통과한 궤적 중 makespan이 가장 짧은 계획을 골라 조각별 담당 로봇을 정답 레이블로 사용합니다.
3. **Transformer로 로봇 할당** — 같은 층의 작업 조각들을 단일 헤드 self-attention으로 함께 처리합니다. 입력은 조각 길이 1개, 각 로봇 베이스에서 조각의 가장 먼 점까지의 XY 거리 3개, 도달 가능 여부 3개, 각 로봇의 현재 위치에서 조각 시작점까지의 XY 거리 3개, 층 내 정규화 순번 1개로 총 11개입니다. 추론 시 각 조각을 도달 가능한 로봇 중 점수가 가장 높은 로봇에 할당합니다.
4. **시간 궤적 생성 및 검증** — 스케줄러가 로봇별 이동·적층·대기 시간을 정하고, 안전거리를 위반할 경우 작업 시작을 늦춥니다. 현재 층의 작업이 모두 끝나면 다음 층을 시작합니다. 생성된 `trajectory.csv`는 검증기로 확인합니다. [WAAM Validator](https://github.com/Ha-An/WAAM_Validator)

공유 모델은 AdamW(학습률 0.001)와 교차 엔트로피 손실을 사용해 최대 12,000회 업데이트합니다. 시드는 47이며, 모델은 은닉 차원 32와 피드포워드 차원 64의 Transformer 인코더 블록 하나를 사용합니다.

## 실험 결과

평가 노트북의 내장 가중치로 실행한 결과, 6개 형상 모두 WAAM Validator 검증을 통과했습니다. Makespan은 작업 시작부터 마지막 로봇의 작업이 끝날 때까지 걸리는 모의 생산시간입니다. 계산시간은 STL과 YAML을 읽기 직전부터 `trajectory.csv` 저장을 마칠 때까지의 경과 시간이며, 학습과 사후 검증은 별도로 수행했습니다.

| 형상 | Makespan (초) | 계산시간 (초) | 검증 |
| --- | ---: | ---: | :---: |
| [01 Honeycomb](results/01) | 927.17 | 16.95 | PASS |
| [02 Spiral](results/02) | 1,457.47 | 35.59 | PASS |
| [03 Triangular truss](results/03) | 1,362.84 | 16.66 | PASS |
| [04 Motor inner](results/04) | 28,229.62 | 181.04 | PASS |
| [05 Twisted shell](results/05) | 75,088.81 | 219.82 | PASS |
| [06 Angle frame](results/06) | 5,312.72 | 9.77 | PASS |

평가한 여섯 형상은 레이블 생성과 학습에도 사용했습니다. 새로운 형상에 대한 일반화 성능은 별도 평가가 필요합니다.

## Colab에서 실행

1. `results/01`부터 `results/06`까지 각 폴더의 `target.stl`과 `config.yaml`을 Google Drive의 `MyDrive/Multi-Robot_WAAM/STL/01/`부터 `STL/06/`까지 같은 번호의 폴더에 복사합니다.
2. **저장된 모델로 평가**하려면 평가 노트북을 Colab에 업로드하고 Drive를 연결합니다. `STL_FOLDER`와 `OUTPUT_FOLDER`를 확인한 뒤 전체 셀을 실행합니다. `WEIGHTS_FILE`을 비워 두면 결과표에 사용한 내장 가중치를 불러옵니다. 평가의 경로 생성·추론·스케줄링은 CPU에서 실행합니다. [평가 노트북](WAAM_Transformer_Evaluation.ipynb)
3. **다시 학습**하려면 계획 노트북을 Colab에 업로드하고 T4 GPU 런타임에서 전체 셀을 실행합니다. 새 가중치는 Drive의 `MyDrive/Multi-Robot_WAAM/results/transformer_planning/<실행ID>/models/Transformer/47/weights.pt`에 저장됩니다. 평가 노트북의 `WEIGHTS_FILE`에 해당 Colab 경로를 지정하면 새 가중치로 평가할 수 있습니다. [계획 노트북](WAAM_Transformer_Planning.ipynb)

## 결과 파일

- 형상별 makespan, 계산시간, 검증 상태를 담은 표. [results.csv](results/results.csv), [summary.csv](results/summary.csv)
- 형상별 입력 STL·YAML과 로봇 ID, 시간, 위치, 동작 모드가 담긴 `trajectory.csv`. [results/](results/)
- 위 결과를 생성할 때 사용한 내장 가중치의 SHA-256 해시. [checkpoint.txt](results/checkpoint.txt)
- 별도로 저장한 시드 47 가중치와 학습 기록. [가중치](models/Transformer/47/weights.pt), [학습 시간](models/Transformer/47/training.json), [학습 곡선](models/Transformer/47/learning_curve.png)
