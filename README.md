# Bancada de Teste de Injetor Eletrônico

Simulador de bancada de teste de injetores de combustível em **STM32F411 (Blackpill)**,
desenvolvido para a disciplina ELT73A – Sistemas Microcontrolados (UTFPR).
RPM e temperatura são simulados por potenciômetros; o sistema controla um PWM de
1 kHz, calcula 12 modelos matemáticos e dispara alarmes de segurança.

▶ [Vídeo de funcionamento](https://www.youtube.com/watch?v=kOD_e2fgREU)

![Bancada montada](docs/bancada.jpg)

## Funcionalidades
- Máquina de 7 estados: IDLE, MENU, CONFIGURAÇÃO, ESTABILIZAÇÃO, TESTE ATIVO, ALARME e RESULTADO
- Controle proporcional de RPM com saída PWM (TIM1, 1 kHz)
- Amostragem a 10 Hz por interrupção de timer (TIM3)
- Alarmes por viscosidade fora da faixa e por botão de emergência (EXTI)
- Interface em LCD 16x2 via I2C, com botões MENU/NEXT e 5 LEDs de status

## Hardware
| Pino | Função |
| --- | --- |
| PA0 / PA1 | ADC: potenciômetros de RPM e temperatura |
| PA8 | PWM do injetor (TIM1 CH1) |
| PA3–PA7 | LEDs de status |
| PA15 | Buzzer |
| PB12 / PB13 | Botões MENU / NEXT |
| PB14 | Botão de emergência (EXTI, borda de descida) |
| PB6 / PB7 | I2C1 (LCD) |

## Periféricos e cálculos
Clock: HSI + PLL, SYSCLK = 96 MHz. APB1 com divisor 2 (48 MHz), então os timers
de APB1 também rodam a 96 MHz.

| Periférico | PSC | ARR | Resultado |
| --- | --- | --- | --- |
| TIM3 | 999 | 9599 | 96 MHz / 1000 / 9600 = **10 Hz** (amostragem de 100 ms) |
| TIM4 | 4999 | 9599 | 96 MHz / 5000 / 9600 = **2 Hz** (base do pisca do alarme) |
| TIM1 (PWM) | 95 | 999 | 96 MHz / 96 / 1000 = **1 kHz** |

Razão cíclica do PWM: `CCR = duty(%) × (ARR + 1) / 100`. No código, `CCR = pwm_saida × 9,99`.

ADC1: 12 bits (0 a 4095), disparo por software, com troca de canal em `ler_adc()` e
média de 8 amostras para reduzir ruído.

## Modelos matemáticos
Executados a cada 100 ms no estado TESTE ATIVO:

```c
// 1  ADC -> RPM (regra de três)
rpm_atual = (float)(adc * 6000.0f) / 4095.0f;

// 2  ADC -> temperatura (regra de três)
temp_atual = (float)(adc * 100.0f) / 4095.0f;

// 3  Filtro de média simples da temperatura
temp_filtrada = (temp_atual + temp_anterior) / 2.0f;
temp_anterior = temp_atual;

// 4  Erro de rotação
erro_rpm = rpm_ref - rpm_atual;

// 5  Erro de temperatura
erro_temp = temp_ref - temp_filtrada;

// 6  Controle proporcional (ganho 0,4)
controle_p = erro_rpm * 0.4f;

// 7  Acúmulo de erro
erro_acumulado += erro_rpm;

// 8  Viscosidade: cai 1 unidade por °C
viscosidade_estimada = 100.0f - temp_filtrada;

// 9  Consumo estimado (unidade simulada)
consumo_estimado = rpm_atual * 0.05f;

// 10 Eficiência volumétrica estimada
eficiencia_volumetrica = (rpm_atual / 6000.0f) * 100.0f;

// 11 Tempo de teste em segundos
tempo_segundos = (float)(HAL_GetTick() - teste_inicio_tick) / 1000.0f;

// 12 Saturação do PWM (0 a 100%)
pwm_saida = controle_p;
if (pwm_saida > 100.0f) pwm_saida = 100.0f;
if (pwm_saida <   0.0f) pwm_saida =   0.0f;
```

O controle atua apenas sobre a RPM. A temperatura define a viscosidade, e o alarme
dispara com viscosidade menor que 10 (risco de vazamento) ou maior que 85 (espessamento).
O teste termina automaticamente após 60 s.

## Como compilar
1. Instale o STM32CubeIDE.
2. `File > Import > Existing Projects into Workspace` e escolha esta pasta.
3. Compile e grave com um ST-Link.

## Limitações conhecidas
- Projeto didático: sensores simulados por potenciômetros, não há injetor real.
- Consumo e eficiência volumétrica são modelos simplificados.
- O botão de emergência só é tratado durante o teste ativo.

## Autores
Matheus Maia e Ryan Monteiro
Prof. Delvanei Gomes Bandeira Jr. · UTFPR
