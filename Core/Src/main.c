/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Bancada de Teste de Injetor Eletronico — Blackpill F411CEU
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c_lcd.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    ESTADO_IDLE,
    ESTADO_MENU,            /* ESCOLHA DE ESTADO (Menu de Navegacao) */
    ESTADO_CONFIGURACAO,
    ESTADO_ESTABILIZACAO,
    ESTADO_TESTE_ATIVO,
    ESTADO_ALARME,
    ESTADO_RESULTADO
} estado_t;

typedef enum {
    ALARME_NENHUM,
    ALARME_VAZAMENTO,
    ALARME_ESPESSAMENTO,
    ALARME_EMERGENCIA
} tipo_alarme_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* --- Limites de engenharia --- */
#define ADC_MAX             4095.0f
#define RPM_MAX             6000.0f
#define TEMP_MAX            100.0f

/* --- Modelo 8: viscosidade linear --- */
#define VISCOSIDADE_BASE    100.0f

/* --- Modelo 9: consumo de fluido --- */
#define FATOR_CONSUMO       0.05f

/* --- Modelo 6: controle proporcional --- */
#define GANHO_PROPORCIONAL  0.4f

/* --- Limites de alarme de viscosidade (escala 0-100) --- */
#define VISC_MINIMA         10.0f   /* temp > 90 C  -> visc < 10 -> risco vazamento  */
#define VISC_MAXIMA         85.0f   /* temp < 15 C  -> visc > 85 -> espessamento     */

/* --- Duracao maxima do teste (Modelo 11 / Fim do Tempo) --- */
#define TEMPO_TESTE_MAX     60.0f   /* segundos */

/* --- Estabilizacao --- */
#define TICKS_ESTAVEL       5
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
/* --- Handle do LCD --- */

volatile uint32_t contador_tim3 = 0;

I2C_LCD_HandleTypeDef lcd1;

/* --- FSM --- */
volatile estado_t      estado_atual = ESTADO_IDLE;
volatile tipo_alarme_t tipo_alarme  = ALARME_NENHUM;

/* --- Flags de interrupcao (escritas na ISR, lidas no while) --- */
volatile uint8_t flag_tim3       = 0;
volatile uint8_t flag_tim4       = 0;
volatile uint8_t flag_emergencia = 0;

/* --- Parametros de referencia (ajustados pelo operador) --- */
float rpm_ref  = 3000.0f;
float temp_ref =   60.0f;

/* --- Leituras e variaveis de processo --- */
float rpm_atual      = 0.0f;
float temp_atual     = 0.0f;
float temp_anterior  = 25.0f;   /* Modelo 3: valor do ciclo anterior */
float temp_filtrada  = 0.0f;    /* Modelo 3: saida do filtro de media */

/* --- Controle --- */
float erro_rpm       = 0.0f;
float erro_temp      = 0.0f;
float controle_p     = 0.0f;
float erro_acumulado = 0.0f;
float pwm_saida      = 0.0f;   /* 0-100 %, mapeado para CCR 0-999 */

/* --- Modelos calculados --- */
float viscosidade_estimada   = 0.0f;
float consumo_estimado       = 0.0f;
float eficiencia_volumetrica = 0.0f;
float tempo_segundos         = 0.0f;

/* --- Auxiliar de tempo de teste --- */
uint32_t teste_inicio_tick = 0;

/* --- Auxiliares de navegacao --- */
uint8_t ticks_estaveis = 0;
uint8_t blink_state    = 0;
uint8_t campo_config   = 0;   /* 0=RPM, 1=Temp, 2=Confirmar */
uint8_t opcao_menu     = 0;   /* 0=Configurar, 1=Iniciar Teste */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);

/* USER CODE BEGIN PFP */
/* Leitura ADC */
uint32_t ler_adc(uint32_t canal);
void     atualizar_leituras(void);

/* Modelos matematicos */
float modelo1_adc_para_rpm(uint32_t adc);
float modelo2_adc_para_temp(uint32_t adc);
void  modelo3_filtro_media(void);
void  modelo4_erro_rpm(void);
void  modelo5_erro_temp(void);
void  modelo6_controle_p(void);
void  modelo7_acumulo_erro(void);
void  modelo8_viscosidade(void);
void  modelo9_consumo(void);
void  modelo10_eficiencia(void);
void  modelo11_tempo(void);
void  modelo12_saturacao_pwm(void);

/* Estados FSM */
void fsm_idle(void);
void fsm_menu(void);
void fsm_configuracao(void);
void fsm_estabilizacao(void);
void fsm_teste_ativo(void);
void fsm_alarme(void);
void fsm_resultado(void);

/* Utilitarios */
void    parar_teste(void);
void    resetar_variaveis(void);
void    atualizar_leds_status(void);
uint8_t botao_pressionado(GPIO_TypeDef *port, uint16_t pin);

/* LCD */
void lcd_mostrar_idle(void);
void lcd_mostrar_menu(void);
void lcd_mostrar_config(void);
void lcd_mostrar_estabilizacao(void);
void lcd_mostrar_teste(void);
void lcd_mostrar_alarme(void);
void lcd_mostrar_resultado(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ==============================================================
   LEITURA ADC - troca de canal por software
   ============================================================== */
uint32_t ler_adc(uint32_t canal)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = canal;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;  /* maximo: estabiliza pots de alta impedancia */
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    /* Descarta primeira leitura apos troca de canal (elimina crosstalk entre CH0 e CH1) */
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    HAL_ADC_GetValue(&hadc1);

    /* Media de 8 amostras — reduz ruido de ~20C para ~2C */
    uint32_t soma = 0;
    for (uint8_t i = 0; i < 8; i++)
    {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        soma += HAL_ADC_GetValue(&hadc1);
    }
    return soma / 8;
}

void atualizar_leituras(void)
{
    rpm_atual  = modelo1_adc_para_rpm (ler_adc(ADC_CHANNEL_0));
    temp_atual = modelo2_adc_para_temp(ler_adc(ADC_CHANNEL_1));
    modelo3_filtro_media();
}

/* ==============================================================
   MODELOS MATEMATICOS
   ============================================================== */

/* Modelo 1 - Escalonamento Linear do ADC para RPM (Regra de Tres)
   Transforma o valor bruto do sensor (0-4095) na rotacao real do motor. */
float modelo1_adc_para_rpm(uint32_t adc)
{
    return (float)(adc * RPM_MAX) / ADC_MAX;
}

/* Modelo 2 - Escalonamento Linear do ADC para Temperatura (Regra de Tres)
   Converte a leitura analogica bruta em graus Celsius de forma direta. */
float modelo2_adc_para_temp(uint32_t adc)
{
    return (float)(adc * TEMP_MAX) / ADC_MAX;
}

/* Modelo 3 - Filtro de Media Aritmetica Simples (Suavizacao de Sinal)
   Elimina ruidos tirando a media simples entre a leitura atual e a anterior. */
void modelo3_filtro_media(void)
{
    temp_filtrada = (temp_atual + temp_anterior) / 2.0f;
    temp_anterior = temp_atual;   /* Atualiza para o proximo ciclo */
}

/* Modelo 4 - Calculo do Erro de Rotacao (Subtracao Direta)
   Mede a distancia entre o RPM desejado pelo operador e o RPM real da bancada. */
void modelo4_erro_rpm(void)
{
    erro_rpm = rpm_ref - rpm_atual;
}

/* Modelo 5 - Calculo do Erro de Temperatura (Subtracao Direta)
   Avalia a discrepancia termica do fluido sob teste em relacao ao alvo. */
void modelo5_erro_temp(void)
{
    erro_temp = temp_ref - temp_filtrada;
}

/* Modelo 6 - Acao de Controle Proporcional (Ganho Direto)
   Multiplica o erro por um fator fixo para gerar uma reacao rapida no motor. */
void modelo6_controle_p(void)
{
    controle_p = erro_rpm * GANHO_PROPORCIONAL;
}

/* Modelo 7 - Acumulo de Erro ao Longo do Tempo (Modelo Aditivo)
   Soma os erros sucessivos para entender o historico de desvios da bancada. */
void modelo7_acumulo_erro(void)
{
    erro_acumulado += erro_rpm;
}

/* Modelo 8 - Decaimento Linear da Viscosidade (Subtracao Fisica Basica)
   Assume que a viscosidade cai 1 unidade para cada 1 grau que a temperatura sobe.
   Escala resultante: 0 (temp=100 C) a 100 (temp=0 C). */
void modelo8_viscosidade(void)
{
    viscosidade_estimada = VISCOSIDADE_BASE - temp_filtrada;
    if (viscosidade_estimada < 0.0f) viscosidade_estimada = 0.0f;
}

/* Modelo 9 - Estimativa de Consumo de Fluido (Multiplicacao por Fator Escalar)
   Calcula o consumo teorico multiplicando a rotacao atual por uma taxa fixa. */
void modelo9_consumo(void)
{
    consumo_estimado = rpm_atual * FATOR_CONSUMO;
}

/* Modelo 10 - Eficiencia Volumetrica Estimada (Razao Percentual)
   Calcula a porcentagem de rendimento em relacao ao limite maximo da maquina. */
void modelo10_eficiencia(void)
{
    eficiencia_volumetrica = (rpm_atual / RPM_MAX) * 100.0f;
}

/* Modelo 11 - Conversao de Unidade de Tempo (Divisao de Escala de Tempo)
   Transforma o contador interno de milissegundos do chip para segundos.
   Tambem sinaliza "Fim do Tempo" quando TEMPO_TESTE_MAX e atingido. */
void modelo11_tempo(void)
{
    uint32_t tempo_ms = HAL_GetTick() - teste_inicio_tick;
    tempo_segundos    = (float)tempo_ms / 1000.0f;
}

/* Modelo 12 - Restricao Fisica / Saturacao do PWM (Logica de Limite Nao-Linear)
   Modela o limite do atuador fisico: sinal de PWM nao pode passar de 100%
   nem ser menor que 0%. */
void modelo12_saturacao_pwm(void)
{
    pwm_saida = controle_p;
    if (pwm_saida > 100.0f) pwm_saida = 100.0f;
    if (pwm_saida <   0.0f) pwm_saida = 0.0f;
}

/* ==============================================================
   ESTADOS DA FSM
   ============================================================== */

/* --- 1. IDLE (Espera) ---
   Aguarda operador pressionar MENU para entrar no menu de escolha. */
void fsm_idle(void)
{
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        opcao_menu   = 0;
        estado_atual = ESTADO_MENU;
        lcd_mostrar_menu();
    }
}

/* --- ESCOLHA DE ESTADO (Menu de Navegacao) ---
   NEXT: alterna entre "Configurar" e "Iniciar Teste".
   MENU: confirma a opcao destacada. */
void fsm_menu(void)
{
    /* NEXT — alterna opcao do menu */
    if (botao_pressionado(GPIOB, GPIO_PIN_13))
    {
        opcao_menu = !opcao_menu;
        lcd_mostrar_menu();
    }

    /* MENU — confirma opcao selecionada */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        if (opcao_menu == 0)
        {
            /* Seleciona Configurar */
            campo_config = 0;
            estado_atual = ESTADO_CONFIGURACAO;
            lcd_mostrar_config();
        }
        else
        {
            /* Seleciona Iniciar Teste -> Estabilizacao */
            ticks_estaveis = 0;
            estado_atual   = ESTADO_ESTABILIZACAO;
            lcd_mostrar_estabilizacao();
        }
    }
}

/* --- 2. CONFIGURACAO (Ajusta Variaveis) ---
   campo_config 0: edita RPM.    NEXT +500 rpm | MENU -> campo Temp
   campo_config 1: edita Temp.   NEXT +5 C     | MENU -> tela de confirmacao
   campo_config 2: confirmacao.  MENU = Salvar -> IDLE | NEXT = Reset -> Menu */
void fsm_configuracao(void)
{
    /* NEXT */
    if (botao_pressionado(GPIOB, GPIO_PIN_13))
    {
        if (campo_config == 0)
        {
            rpm_ref += 500.0f;
            if (rpm_ref > RPM_MAX) rpm_ref = 500.0f;
            lcd_mostrar_config();
        }
        else if (campo_config == 1)
        {
            temp_ref += 5.0f;
            if (temp_ref > 90.0f) temp_ref = 20.0f;
            lcd_mostrar_config();
        }
        else /* campo_config == 2: NEXT = Reset / Voltar ao menu */
        {
            campo_config = 0;
            opcao_menu   = 0;
            estado_atual = ESTADO_MENU;
            lcd_mostrar_menu();
        }
    }

    /* MENU */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        if (campo_config == 0)
        {
            /* Avanca para campo Temp */
            campo_config = 1;
            lcd_mostrar_config();
        }
        else if (campo_config == 1)
        {
            /* Avanca para tela de confirmacao */
            campo_config = 2;
            lcd_mostrar_config();
        }
        else /* campo_config == 2: MENU = Salvar Parametros -> IDLE */
        {
            campo_config = 0;
            estado_atual = ESTADO_IDLE;
            lcd_mostrar_idle();
        }
    }
}

/* --- 3. ESTABILIZACAO (Aguarda Fluido) ---
   Aguarda leituras estabilizarem (TICKS_ESTAVEL amostras consecutivas
   sem variacao significativa) para entrar em TESTE ATIVO.
   MENU = Reconhece Erro / cancela -> volta ao MENU. */
void fsm_estabilizacao(void)
{
    static float rpm_ant = 0.0f, temp_ant = 0.0f;

    if (flag_tim3)
    {
        flag_tim3 = 0;
        atualizar_leituras();

        if (fabsf(rpm_atual - rpm_ant)  < 50.0f &&
            fabsf(temp_atual - temp_ant) < 2.0f)
            ticks_estaveis++;
        else
            ticks_estaveis = 0;

        rpm_ant  = rpm_atual;
        temp_ant = temp_atual;

        lcd_mostrar_estabilizacao();

        if (ticks_estaveis >= TICKS_ESTAVEL)
        {
            /* Leituras Estabilizadas: inicia teste */
            teste_inicio_tick = HAL_GetTick();
            HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
            estado_atual = ESTADO_TESTE_ATIVO;
            lcd_mostrar_teste();
        }
    }

    /* MENU = Reconhece Erro -> volta ao ESCOLHA DE ESTADO */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        opcao_menu   = 0;
        estado_atual = ESTADO_MENU;
        lcd_mostrar_menu();
    }
}

/* --- 4. TESTE ATIVO (Executando 12 Modelos) ---
   A cada tick de 100ms executa a cadeia completa de modelos.
   VERIFICACAO DE SEGURANÇA é feita inline apos os calculos.
   NEXT   = volta ao ESCOLHA DE ESTADO (interrompe teste).
   MENU   = encerra o teste manualmente -> RESULTADO.
   PB14   = Botao Emergencia -> ALARME (via EXTI).
   Tempo  = Fim do Tempo automatico -> RESULTADO. */
void fsm_teste_ativo(void)
{
    /* Emergencia (PB14 EXTI) — prioridade maxima */
    if (flag_emergencia)
    {
        flag_emergencia = 0;
        tipo_alarme = ALARME_EMERGENCIA;
        parar_teste();
        estado_atual = ESTADO_ALARME;
        lcd_mostrar_alarme();
        return;
    }

    /* NEXT — interrompe e volta ao ESCOLHA DE ESTADO */
    if (botao_pressionado(GPIOB, GPIO_PIN_13))
    {
        parar_teste();
        opcao_menu   = 0;
        estado_atual = ESTADO_MENU;
        lcd_mostrar_menu();
        return;
    }

    /* Tick de amostragem 100ms */
    if (flag_tim3)
    {
        flag_tim3 = 0;
        atualizar_leituras();

        /* --- Cadeia dos 12 modelos --- */
        modelo4_erro_rpm();
        modelo5_erro_temp();
        modelo6_controle_p();
        modelo12_saturacao_pwm();

        /* Aplica PWM: pwm_saida 0-100% -> CCR 0-999 (TIM1, ARR=999) */
        uint32_t ccr = (uint32_t)(pwm_saida * 9.99f);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);

        modelo7_acumulo_erro();
        modelo8_viscosidade();
        modelo9_consumo();
        modelo10_eficiencia();
        modelo11_tempo();

        /* --- VERIFICACAO DE SEGURANCA ---
           Fuga grave: viscosidade abaixo do limite (fluido muito fino) */
        if (viscosidade_estimada < VISC_MINIMA)
        {
            tipo_alarme = ALARME_VAZAMENTO;
            parar_teste();
            estado_atual = ESTADO_ALARME;
            lcd_mostrar_alarme();
            return;
        }
        /* Espessamento: viscosidade acima do limite (fluido muito grosso) */
        if (viscosidade_estimada > VISC_MAXIMA)
        {
            tipo_alarme = ALARME_ESPESSAMENTO;
            parar_teste();
            estado_atual = ESTADO_ALARME;
            lcd_mostrar_alarme();
            return;
        }

        /* Fim do Tempo: encerra automaticamente apos TEMPO_TESTE_MAX */
        if (tempo_segundos >= TEMPO_TESTE_MAX)
        {
            parar_teste();
            estado_atual = ESTADO_RESULTADO;
            lcd_mostrar_resultado();
            return;
        }

        /* Tudo OK: continua o teste */
        atualizar_leds_status();
        lcd_mostrar_teste();
    }

    /* MENU — encerramento manual -> RESULTADO */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        parar_teste();
        estado_atual = ESTADO_RESULTADO;
        lcd_mostrar_resultado();
    }
}

/* --- 5. ALARME! (Corta PWM) ---
   PWM ja foi cortado em parar_teste().
   LEDs e buzzer piscam via TIM4.
   MENU = operador reconhece -> RESULTADO. */
void fsm_alarme(void)
{
    /* Blink LEDs e buzzer via TIM4 */
    if (flag_tim4)
    {
        flag_tim4   = 0;
        blink_state = !blink_state;
        GPIO_PinState s = blink_state ? GPIO_PIN_SET : GPIO_PIN_RESET;
        HAL_GPIO_WritePin(GPIOA,
            GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7, s);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, s);  /* buzzer */
    }

    /* MENU — operador reconhece o alarme -> RESULTADO */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        HAL_GPIO_WritePin(GPIOA,
            GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_15,
            GPIO_PIN_RESET);
        estado_atual = ESTADO_RESULTADO;
        lcd_mostrar_resultado();
    }
}

/* --- 6. RESULTADO (Dados Finais) ---
   Exibe dados finais do teste.
   LCD atualizado a 10 Hz via flag_tim3 para nao saturar o barramento I2C.
   MENU volta ao IDLE. */
void fsm_resultado(void)
{
    /* Atualiza display a 10 Hz (flag do TIM3) — evita I2C contínuo */
    if (flag_tim3)
    {
        flag_tim3 = 0;
        lcd_mostrar_resultado();
    }

    /* MENU volta ao IDLE */
    if (botao_pressionado(GPIOB, GPIO_PIN_12))
    {
        resetar_variaveis();
        estado_atual = ESTADO_IDLE;
        lcd_mostrar_idle();
    }
}

/* ==============================================================
   UTILITARIOS
   ============================================================== */

void parar_teste(void)
{
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    pwm_saida = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
}

void resetar_variaveis(void)
{
    erro_rpm               = 0.0f;
    erro_temp              = 0.0f;
    controle_p             = 0.0f;
    erro_acumulado         = 0.0f;
    pwm_saida              = 0.0f;
    viscosidade_estimada   = 0.0f;
    consumo_estimado       = 0.0f;
    eficiencia_volumetrica = 0.0f;
    tempo_segundos         = 0.0f;
    temp_anterior          = 25.0f;
    temp_filtrada          = 0.0f;
    teste_inicio_tick      = 0;
    tipo_alarme            = ALARME_NENHUM;
    ticks_estaveis         = 0;
    blink_state            = 0;
    campo_config           = 0;
    opcao_menu             = 0;
    flag_emergencia        = 0;
    flag_tim3              = 0;
    flag_tim4              = 0;
}

/* Barra de LEDs proporcional ao erro de RPM */
void atualizar_leds_status(void)
{
    float erro_norm = fabsf(erro_rpm) / (rpm_ref + 0.01f);
    uint8_t leds;

    if      (erro_norm < 0.04f) leds = 5;
    else if (erro_norm < 0.08f) leds = 4;
    else if (erro_norm < 0.12f) leds = 3;
    else if (erro_norm < 0.20f) leds = 2;
    else                        leds = 1;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, leds >= 1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, leds >= 2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, leds >= 3 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, leds >= 4 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, leds >= 5 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Debounce simples por polling */
uint8_t botao_pressionado(GPIO_TypeDef *port, uint16_t pin)
{
    if (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET)
    {
        HAL_Delay(20);
        if (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET)
        {
            while (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);
            return 1;
        }
    }
    return 0;
}

/* ==============================================================
   TELAS DO LCD
   ============================================================== */

/* Tela 1: IDLE */
void lcd_mostrar_idle(void)
{
    lcd_clear(&lcd1);
    lcd_gotoxy(&lcd1, 0, 0);
    lcd_puts(&lcd1, "  TESTE INJETOR ");
    lcd_gotoxy(&lcd1, 0, 1);
    lcd_puts(&lcd1, " [MENU] iniciar ");
}

/* Tela ESCOLHA DE ESTADO: cursor ">" indica opcao selecionada */
void lcd_mostrar_menu(void)
{
    lcd_clear(&lcd1);
    lcd_gotoxy(&lcd1, 0, 0);
    lcd_puts(&lcd1, opcao_menu == 0 ? ">Configurar     " : " Configurar     ");
    lcd_gotoxy(&lcd1, 0, 1);
    lcd_puts(&lcd1, opcao_menu == 1 ? ">Iniciar Teste  " : " Iniciar Teste  ");
}

/* Tela 2: CONFIGURACAO
   campo_config 0 e 1: edicao de valores com cursor "<".
   campo_config 2: confirmacao de salvar ou resetar. */
void lcd_mostrar_config(void)
{
    char buf[17];

    if (campo_config == 2)
    {
        lcd_clear(&lcd1);
        lcd_gotoxy(&lcd1, 0, 0);
        lcd_puts(&lcd1, "Salvar?  [MENU] ");
        lcd_gotoxy(&lcd1, 0, 1);
        lcd_puts(&lcd1, "Voltar   [NEXT] ");
        return;
    }

    int rpm_int  = (int)rpm_ref;
    int temp_int = (int)temp_ref;
    lcd_clear(&lcd1);
    lcd_gotoxy(&lcd1, 0, 0);
    snprintf(buf, 17, "RPM ref: %4d  %s", rpm_int,  campo_config == 0 ? "<" : " ");  /* 16 */
    lcd_puts(&lcd1, buf);
    lcd_gotoxy(&lcd1, 0, 1);
    snprintf(buf, 17, "Temp ref:%3dC  %s", temp_int, campo_config == 1 ? "<" : " "); /* 16 */
    lcd_puts(&lcd1, buf);
}

/* Tela 3: ESTABILIZACAO
   Sem lcd_clear() — ambas as linhas sao sempre 16 chars,
   sobrescrevendo o conteudo anterior sem flickering. */
void lcd_mostrar_estabilizacao(void)
{
    char buf[17];
    int rpm_int  = (int)rpm_atual;
    int temp_int = (int)temp_atual;
    lcd_gotoxy(&lcd1, 0, 0);
    lcd_puts(&lcd1, "Estabilizando...");   /* exatamente 16 chars */
    lcd_gotoxy(&lcd1, 0, 1);
    snprintf(buf, 17, "R:%4d T:%3dC   ", rpm_int, temp_int);  /* 16 chars */
    lcd_puts(&lcd1, buf);
}

/* Tela 4: TESTE ATIVO
   Linha 0: RPM e Temperatura filtrada          (16 chars exatos)
   Linha 1: Viscosidade, Duty PWM e tempo(s)    (16 chars exatos) */
void lcd_mostrar_teste(void)
{
    char buf[17];
    int rpm_int   = (int)rpm_atual;
    int temp_int  = (int)temp_filtrada;
    int visc_int  = (int)viscosidade_estimada;
    int pwm_int   = (int)pwm_saida;
    int tempo_int = (int)tempo_segundos;

    /* "R:XXXX  T:XXXC  " = 2+4+2+2+3+1+2 = 16 */
    lcd_gotoxy(&lcd1, 0, 0);
    snprintf(buf, 17, "R:%4d  T:%3dC  ", rpm_int, temp_int);
    lcd_puts(&lcd1, buf);

    /* "V:XXX D:XXX% XXs" = 2+3+1+2+3+1+1+2+1 = 16 */
    lcd_gotoxy(&lcd1, 0, 1);
    snprintf(buf, 17, "V:%3d D:%3d%% %2ds", visc_int, pwm_int, tempo_int);
    lcd_puts(&lcd1, buf);
}

/* Tela 5: ALARME */
void lcd_mostrar_alarme(void)
{
    lcd_clear(&lcd1);
    lcd_gotoxy(&lcd1, 0, 0);
    lcd_puts(&lcd1, "!! ALARME !!    ");
    lcd_gotoxy(&lcd1, 0, 1);
    switch (tipo_alarme)
    {
        case ALARME_VAZAMENTO:    lcd_puts(&lcd1, "Risco vazamento "); break;
        case ALARME_ESPESSAMENTO: lcd_puts(&lcd1, "Visc. alta      "); break;
        case ALARME_EMERGENCIA:   lcd_puts(&lcd1, "Emergencia      "); break;
        default:                  lcd_puts(&lcd1, "Falha geral     "); break;
    }
}

/* Tela 6: RESULTADO
   Alterna a cada 5s entre duas telas de dados finais. */
void lcd_mostrar_resultado(void)
{
    static uint8_t  tela        = 0;
    static uint32_t ultimo_tick = 0;
    char buf[17];

    if (HAL_GetTick() - ultimo_tick > 5000)
    {
        tela        = !tela;
        ultimo_tick = HAL_GetTick();
    }

    if (tela == 0)
    {
        /* Tela A: consumo estimado e eficiencia volumetrica */
        int cons_int = (int)consumo_estimado;
        int efic_int = (int)eficiencia_volumetrica;
        /* "Cons:  XXX L/min" = 5+5+6 = 16 (sem espaco final) */
        lcd_gotoxy(&lcd1, 0, 0);
        snprintf(buf, 17, "Cons:%5d L/min", cons_int);
        lcd_puts(&lcd1, buf);
        /* "Efic:    XXX%   " = 5+4+3+1+3 = 16 */
        lcd_gotoxy(&lcd1, 0, 1);
        snprintf(buf, 17, "Efic:    %3d%%   ", efic_int);
        lcd_puts(&lcd1, buf);
    }
    else
    {
        /* Tela B: erro medio por amostra e tempo total de teste
           erro_medio = erro_acumulado / n_amostras
           n_amostras = tempo_segundos * 10 (TIM3 a 10 Hz)        */
        float n_amostras = tempo_segundos * 10.0f;
        float erro_medio = (n_amostras > 0.0f) ? (erro_acumulado / n_amostras) : 0.0f;
        int   err_int    = (int)erro_medio;
        int   tempo_int  = (int)tempo_segundos;

        /* "ErrMed: XXXX rpm" = 8+4+1+3 = 16 */
        lcd_gotoxy(&lcd1, 0, 0);
        snprintf(buf, 17, "ErrMed: %4d rpm", err_int);
        lcd_puts(&lcd1, buf);
        /* "Tempo:    XXXs  " = 7+5+1+3 = 16 */
        lcd_gotoxy(&lcd1, 0, 1);
        snprintf(buf, 17, "Tempo: %5ds   ", tempo_int);
        lcd_puts(&lcd1, buf);
    }
}

/* USER CODE END 0 */

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();

  /* USER CODE BEGIN 2 */

  lcd1.hi2c    = &hi2c1;
  lcd1.address = 0x4E;   /* 0x27 << 1 */
  lcd_init(&lcd1);

  HAL_TIM_Base_Start_IT(&htim3);
  HAL_TIM_Base_Start_IT(&htim4);

  lcd_mostrar_idle();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    switch (estado_atual)
    {
        case ESTADO_IDLE:          fsm_idle();          break;
        case ESTADO_MENU:          fsm_menu();          break;
        case ESTADO_CONFIGURACAO:  fsm_configuracao();  break;
        case ESTADO_ESTABILIZACAO: fsm_estabilizacao(); break;
        case ESTADO_TESTE_ATIVO:   fsm_teste_ativo();   break;
        case ESTADO_ALARME:        fsm_alarme();        break;
        case ESTADO_RESULTADO:     fsm_resultado();     break;
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM            = 16;
  RCC_OscInitStruct.PLL.PLLN            = 192;
  RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ            = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                    |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

/**
  * @brief ADC1 Initialization Function
  */
static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */
  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */
  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance                   = ADC1;
  hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode          = DISABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion       = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  sConfig.Channel      = ADC_CHANNEL_0;
  sConfig.Rank         = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN ADC1_Init 2 */
  /* USER CODE END ADC1_Init 2 */
}

/**
  * @brief I2C1 Initialization Function
  */
static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */
  /* USER CODE END I2C1_Init 0 */
  /* USER CODE BEGIN I2C1_Init 1 */
  /* USER CODE END I2C1_Init 1 */

  hi2c1.Instance             = I2C1;
  hi2c1.Init.ClockSpeed      = 100000;
  hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1     = 0;
  hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2     = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN I2C1_Init 2 */
  /* USER CODE END I2C1_Init 2 */
}

/**
  * @brief TIM1 Initialization Function — PWM injetor 1kHz
  */
static void MX_TIM1_Init(void)
{
  /* USER CODE BEGIN TIM1_Init 0 */
  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef         sClockSourceConfig    = {0};
  TIM_MasterConfigTypeDef        sMasterConfig         = {0};
  TIM_OC_InitTypeDef             sConfigOC             = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig  = {0};

  /* USER CODE BEGIN TIM1_Init 1 */
  /* USER CODE END TIM1_Init 1 */

  htim1.Instance               = TIM1;
  htim1.Init.Prescaler         = 95;    /* 96MHz/96 = 1MHz  */
  htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim1.Init.Period            = 999;   /* 1MHz/1000 = 1kHz */
  htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode       = TIM_OCMODE_PWM1;
  sConfigOC.Pulse        = 500;
  sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

  sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime         = 0;
  sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM1_Init 2 */
  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
}

/**
  * @brief TIM3 Initialization Function — amostragem 10Hz (100ms)
  */
static void MX_TIM3_Init(void)
{
  /* USER CODE BEGIN TIM3_Init 0 */
  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef  sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig      = {0};

  /* USER CODE BEGIN TIM3_Init 1 */
  /* USER CODE END TIM3_Init 1 */

  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 9599;  /* 96MHz/9600 = 10kHz */
  htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim3.Init.Period            = 999;   /* 10kHz/1000 = 10Hz  */
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM3_Init 2 */
  /* USER CODE END TIM3_Init 2 */
}

/**
  * @brief TIM4 Initialization Function — blink alarme 2Hz (500ms)
  */
static void MX_TIM4_Init(void)
{
  /* USER CODE BEGIN TIM4_Init 0 */
  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef  sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig      = {0};

  /* USER CODE BEGIN TIM4_Init 1 */
  /* USER CODE END TIM4_Init 1 */

  htim4.Instance               = TIM4;
  htim4.Init.Prescaler         = 9599;  /* 96MHz/9600 = 10kHz */
  htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim4.Init.Period            = 4999;  /* 10kHz/5000 = 2Hz   */
  htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM4_Init 2 */
  /* USER CODE END TIM4_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA,
      GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_15,
      GPIO_PIN_RESET);

  /* LEDs PA3-PA7 e buzzer PA15 */
  GPIO_InitStruct.Pin   = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                         |GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_15;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Botoes MENU PB12 e NEXT PB13 */
  GPIO_InitStruct.Pin  = GPIO_PIN_12|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Botao emergencia PB14 — EXTI falling */
  GPIO_InitStruct.Pin  = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* Callback dos timers TIM3 e TIM4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) flag_tim3 = 1;
    if (htim->Instance == TIM4) flag_tim4 = 1;
}

/* Callback do botao de emergencia PB14 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_14)
        flag_emergencia = 1;
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif
