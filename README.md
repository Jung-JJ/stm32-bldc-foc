# STM32 BLDC FOC

## 프로젝트 소개

NUCLEO-F446RE로 BLDC 모터의 전류, 속도, 위치를 제어하는 FOC 펌웨어입니다.
SimpleFOC 라이브러리는 쓰지 않고 Clarke/Park 변환, 전류 PI, 속도 PI, 위치 제어를 직접 작성했습니다.

![제어 구조](docs/structure.png)

전체 개발 과정과 시험 데이터는 개발 보고서([Word](docs/Report.docx), [PDF](docs/Report.pdf))에 있습니다.

## 동작 영상

그림을 누르면 유튜브 영상이 열립니다.

| 속도 제어 | 위치 제어 |
|---|---|
| <a href="https://youtu.be/Aw37YtHZXIg"><img src="docs/speed.gif" width="360"></a> | <a href="https://youtu.be/_Qo5G2TdcjQ"><img src="docs/position.gif" width="360"></a> |
| [유튜브에서 보기](https://youtu.be/Aw37YtHZXIg) | [유튜브에서 보기](https://youtu.be/_Qo5G2TdcjQ) |

## 하드웨어

| 항목 | 부품 |
|---|---|
| MCU | NUCLEO-F446RE (180MHz) |
| 모터 드라이버 | SimpleFOC Shield v3.2 (DRV8313) |
| 전류 센서 | ACS712 2상 측정, 1/2 분압 후 ADC |
| 엔코더 | AS5600 (I2C, 12bit) |
| 모터 | 2804 BLDC, 7극쌍 |

| 핀 | 용도 |
|---|---|
| PA8, PA9, PA10 | TIM1 PWM 3상 (20kHz) |
| PB5 | 드라이버 Enable |
| PA0, PA1 | 상전류 (ADC1, ADC2 동시 변환) |
| PB6, PB7 | AS5600 I2C1 |
| PA2, PA3 | USART2 (ST-LINK) |

<img src="docs/hardware.jpg" width="420">

## 제어

| 제어 | 주기 | 내용 |
|---|---|---|
| 전류 PI | 20kHz | 대역폭 10Hz, anti-windup, 전압 벡터 제한 |
| 속도 PI | 20ms | PI + 마찰 보상, 전류 명령 최대 1.5A |
| 위치 P | 20ms | 남은 거리에 맞춰 감속, ±1도 안이면 정지 |

전류는 PWM에 맞춰 ADC로 읽고 32개 이동평균을 거칩니다. 엔코더는 2ms마다 읽고, 그 사이 전기각은 속도로 예측합니다.
전류 대역폭은 처음에 더 높게 잡았다가 센서 노이즈 때문에 10Hz로 낮췄습니다.

## 전류 센서 문제

처음에는 실드의 전류 센서가 제대로 동작하지 않았습니다. 데이터시트를 보니 ACS712는 5V용인데 실드는 3.3V를 주고 있었습니다.
3.3V 자리에 5V를 넣고, STM32의 ADC는 3.3V까지만 받으므로 센서 출력을 10kΩ 저항 2개로 절반으로 낮췄습니다.

<img src="docs/divider.jpg" width="420">

PWM을 켜면 ADC 값의 폭이 43카운트에서 221카운트로 커졌습니다. 타이머 신호로 ADC를 시작해 PWM 주기마다 같은 시점에 읽게 하자 48카운트로 줄었습니다.

## 30RPM 문제

30RPM에서 모터가 돌다가 멈칫거렸습니다. 로그를 보니 저속에서는 속도 PI가 만드는 전류가 작아서 마찰을 바로 이기지 못하는 것으로 보였습니다.
게인을 전체 속도에서 올리지 않고, 목표 40RPM 이하에서만 Kp와 기동 보상 전류를 올렸습니다. 40~60RPM은 두 값을 섞어서 갑자기 바뀌지 않게 했습니다.

![30RPM 비교](docs/30rpm.png)

1차는 저속 게인을 넣기 전 코드, 3차는 저속 게인을 넣은 코드입니다. 배선을 바꾼 뒤라서 1차 코드도 같은 배선에서 다시 시험해 비교했습니다. 6회 평균으로 속도 표준편차가 24.3RPM에서 15.2RPM으로 줄었습니다. 두 시험의 전류 센서 영점이 조금 달라서 그 영향도 일부 있습니다. 이 비교는 속도 제어 주기가 10~12ms일 때 측정했습니다.

지금 코드는 게인은 그대로 두고, 속도와 위치 제어 주기를 따로 만든 6-Step 제어기와 같은 20ms로 맞춘 것입니다.

## 결과

제어 주기 20ms, 무부하, 정방향과 역방향 3회씩 6회를 두 번 돌린 12회 평균입니다. 시험 전에 전류 센서 영점을 다시 보정했습니다. 속도는 마지막 2초 구간으로 계산했습니다.

| 목표 | 평균 속도 | 표준편차 |
|---|---|---|
| 30RPM | 35.3RPM | 18.3RPM |
| 100RPM | 102.4RPM | 9.1RPM |
| 200RPM | 202.5RPM | 11.7RPM |

위치는 360도 이동 시험에서 12회 모두 약 0.7초에 목표에 도착했고, 마지막 2초의 평균 오차는 0.61도입니다. 그중 6회는 도착한 뒤 ±2도를 잠깐 벗어났습니다. ±2도 정착 시간은 0.7~9.9초이고, 1회는 기록이 끝날 때까지 정착하지 못했습니다.

20ms로 처음 시험했을 때는 100RPM 표준편차가 13.6RPM이었습니다. 전류 센서 영점 오차가 약 21mA에서 3mA로 줄자 같은 6회 시험에서 8.2RPM으로 줄었습니다.

## 아쉬운 점

- 30RPM은 멈칫거림은 줄었지만 아직 속도가 많이 흔들립니다.
- 위치 이동 때 목표를 1.0~9.5도 지나쳤다가 돌아옵니다. 마찰 보상이 계속 같은 방향으로 밀어서 감속이 늦는 것으로 보입니다. 위치 게인 0.5, 0.8, 1.0, 1.2를 비교해 1.2로 정했습니다. 1.0일 때는 최대 16.6도였습니다.
- 8~9초 간격으로 축이 순간적으로 튑니다. 200RPM 표준편차도 이 튐 때문에 커졌습니다. 전류 측정에 섞이는 주기적인 잡음으로 추정하고, 센서 배선과 전원부터 확인하려고 합니다.
- 전류 센서 영점이 조금만 틀어져도 전기각 1회전마다 속도가 흔들립니다. 다음에는 운전 중에 영점을 보정하는 방법을 시험해 보려고 합니다.

## 폴더

```
Core/Src/main.c             초기화, 속도/위치 제어 루프
Core/Src/current_sensor.c   ADC 인터럽트, 전류 측정, 전류 제어 실행
Core/Src/current_control.c  d, q축 전류 PI
Core/Src/speed_control.c    속도 PI, 마찰 보상, 저속 게인
Core/Src/encoder.c          AS5600 각도, 속도, 전기각
Core/Src/motor_alignment.c  시작할 때 전기각 0도 맞추기
Core/Src/motor_safety.c     과전류, 센서 이상 시 정지
Core/Src/auto_test.c        PC 자동 시험
AutoTest/                   PC 쪽 시험 프로그램 (Python)
```

## 실행

STM32CubeIDE에서 `File > Import > Existing Projects into Workspace`로 열고 빌드합니다.
전원을 켜면 전기각을 맞추느라 모터가 한 번 움직입니다.

직접 돌릴 때는 Live Expressions에서 값을 바꿉니다.

| 변수 | 동작 |
|---|---|
| `test_motor_start = 1` | 시작 |
| `speed_ref_rpm` | 목표 속도 (RPM) |
| `position_mode = 1`, `position_ref_deg` | 위치 제어, 목표 각도 (도) |
| `test_motor_stop = 1` | 정지 |

자동 시험은 `AutoTest/INSTALL.bat`을 한 번 실행한 뒤 `AutoTest/START_TESTS.bat`으로 시작합니다. 결과는 `AutoTest/results`에 CSV와 그래프로 저장됩니다.
