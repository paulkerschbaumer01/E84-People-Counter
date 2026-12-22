#include "processing.h"

static cfloat32_t* range2; //pointer to array after first fft
static cfloat32_t* doppler2; //pointer to array after second fft
static cfloat32_t* range3; //pointer to array after first fft
static cfloat32_t* doppler3; //pointer to array after second fft

static float32_t win_range[P1_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP];
static float g_heatmap[HM_NY * HM_NX];

static volatile uint32_t g_ms_ticks = 0U;
static volatile bool g_ms_flag = false;
static volatile uint8_t heatmap_timer_cb = 0U;

static uint32_t total_time_elapsed = 0U;
static uint32_t processed_frames = 0U;

// #define MEASURE_TIME

//#define RAW_DUMP //dumps raw radar data in binary over uart
// #define FRAME_DUMP //dumps entire frame in binary over uart
// #define MAX_PRINT //prints detected peaks in ascii over uart 

#include "cybsp.h"

static void debug_uart_write_raw(const uint8_t *data, uint32_t len)
{
    Cy_SCB_UART_PutArrayBlocking(CYBSP_DEBUG_UART_HW, (void *)data, len);
}

static void heatmap_timer()
{
  heatmap_timer_cb = 1U;
}

void SysTick_Handler(void)
{
    g_ms_ticks++;
    g_ms_flag = true;

    if((g_ms_ticks % HEATMAP_TIME_STEPS_MS) == 0)
      heatmap_timer();
}

bool ms_timer_init_systick(uint32_t cpu_hz)
{
    if (cpu_hz < 1000U) {
        return false;
    }

    g_ms_ticks = 0U;
    g_ms_flag = false;

    /* 1 ms reload value; SysTick is a 24-bit counter (max 0xFFFFFF) */
    const uint32_t ticks = (cpu_hz / 1000U) - 1U;
    if (ticks > SysTick_LOAD_RELOAD_Msk) {
        return false;
    }

    return (SysTick_Config(ticks + 1U) == 0U);
}

uint32_t ms_timer_now(void)
{
    return g_ms_ticks;
}

static void subtract_chirp_mean_f32(
    float32_t *buf,
    uint32_t samples_per_chirp,
    uint32_t chirps_per_frame)
{
    const float inv_n = 1.0f / (float)samples_per_chirp;

    for (uint32_t c = 0U; c < chirps_per_frame; c++) {
        float32_t *chirp = &buf[c * samples_per_chirp];
        float sum = 0.0f;

        for (uint32_t s = 0U; s < samples_per_chirp; s++) {
            sum += chirp[s];
        }

        const float mean = sum * inv_n;
        for (uint32_t s = 0U; s < samples_per_chirp; s++) {
            chirp[s] -= mean;
        }
    }
}

void processing_init(struct radar_config radar_configs)
{
  range2 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));
  range3 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));
  doppler2 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));
  doppler3 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));

  ifx_window_hamming_f32(win_range, radar_configs.samples_per_chirp);
  ms_timer_init_systick(400000000);
}


static void heatmap_accumulate(float x, float y, float weight)
{
    if (x < HM_X_MIN || x >= HM_X_MAX || y < HM_Y_MIN || y >= HM_Y_MAX) {
        return;
    }
    uint32_t gx = (uint32_t)(((x - HM_X_MIN) / (HM_X_MAX - HM_X_MIN)) * HM_NX);
    uint32_t gy = (uint32_t)(((y - HM_Y_MIN) / (HM_Y_MAX - HM_Y_MIN)) * HM_NY);
    g_heatmap[gy * HM_NX + gx] += weight;
}

static void clearHeatmap()
{
  for(uint32_t i = 0U; i < (HM_NY * HM_NX); i++)
    g_heatmap[i] = 0U;
}

static void scaleHeatmap()
{
  float32_t max = 1;
  float32_t scale = 0;
  for(uint32_t i = 0U; i < (HM_NY * HM_NX); i++)
    if(g_heatmap[i] > max)
      max = g_heatmap[i];

  scale = 100 / max;
  for(uint32_t i = 0U; i < (HM_NY * HM_NX); i++)
    g_heatmap[i] *= scale;
}

static void printHeatmap(void)
{
  printf("HM_SPARSE:%u,%u:", (unsigned int)HM_NX, (unsigned int)HM_NY);

  uint32_t emitted = 0U;
  for (uint32_t i = 0U; i < (HM_NY * HM_NX); i++)
  {
    const uint32_t v = (uint32_t)g_heatmap[i];
    if (v >= HM_PRINT_THRESHOLD)
    {
      if (emitted > 0U)
      {
        printf(",");
      }
      printf("%u:10", (unsigned int)i/*, (unsigned int)v*/);
      emitted++;
    }
  }
  printf("\n");
}


static void compute_positions(struct radar_config radar_configs, float32_t* radar_rx2_f32)
{
  const uint32_t n_range = radar_configs.samples_per_chirp / 2U;
  const uint32_t n_doppler = radar_configs.chirps_per_frame;
  const float delta_r = 3.0e8f / (2.0f * (P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ - P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ)); /* 0.0375 m for 4 GHz */
  const float thresh = 1200.0f; /* tune to your magnitude scale */

  const float c = 3.0e8f;
  const float f_center = 0.5f * (P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ + P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ);
  const float lambda = c / f_center;          /* ~5 mm at 60 GHz */
  const float d_ant = lambda * 0.5f;          /* ~2.5 mm spacing (half-wavelength) */
  const float phase_offset = -1.2f;            /* calibrate later with target at 0 deg */
  float32_t max;
  uint32_t idx_max = 0;

  // 27 for ~ 8m
  for (uint32_t r = 1U; r < 27 /*n_range*/; r++) 
  {
    const float32_t factor = exp(r * 0.13) * 0.3;
    for (uint32_t d = 1U; d < n_doppler; d++) 
    {
      const uint32_t idx = r * n_doppler + d;
     
      //printf("test\n");
      //printf("exp: %.2f\n", factor);
      if ((float32_t)(radar_rx2_f32[idx] * factor) <= thresh) 
        continue;

      float re2 = ((float32_t *)doppler2)[2U * idx];
      float im2 = ((float32_t *)doppler2)[2U * idx + 1U];
      float re3 = ((float32_t *)doppler3)[2U * idx];
      float im3 = ((float32_t *)doppler3)[2U * idx + 1U];

      /* Z_diff = Z2 * conj(Z3) */
      float diff_re = re2 * re3 + im2 * im3;
      float diff_im = im2 * re3 - re2 * im3;

      float dphi = atan2f(diff_im, diff_re) - phase_offset;

      /* Wrap dphi into [-pi, pi] if needed */
      if (dphi > 3.14159265f)  dphi -= 6.28318530f;
      if (dphi < -3.14159265f) dphi += 6.28318530f;

      /* sin(theta) = (lambda * dphi) / (2 * pi * d_ant) */
      float s = (lambda * dphi) / (2.0f * 3.14159265f * d_ant);
      if (s > 1.0f)  s = 1.0f;
      if (s < -1.0f) s = -1.0f;

      float theta_rad = asinf(s);

      float dist_m = (float)r * delta_r;
      float x = dist_m * sinf(theta_rad);   /* left / right */
      float y = dist_m * cosf(theta_rad);   /* forward */

      heatmap_accumulate(x, y, radar_rx2_f32[idx] * factor/* * exp(r * 0.13) * 0.3*/);
      //printf("x=%.2f, y=%.2f\n", x, y);
      //printf("dist=%.2fm  angle=%.1fdeg  (x=%.2f, y=%.2f)\n",
      //       dist_m, theta_deg, x, y);
    }
  }
}

// ATTENTION! radar_rxN are initialized and written in the calling function, might be NULL if not used!!!
void process_radar(float32_t* radar_rx1, float32_t* radar_rx2_f32, float32_t* radar_rx3_f32, struct radar_config radar_configs)
{
  uint32_t t0_ms = ms_timer_now();

  //output all radar data in binary over uart
  #ifdef RAW_DUMP
    static const uint8_t sync[4] = {'R', 'D', 'M', 'P'};
    uint32_t bytes = radar_configs.samples_per_chirp
                   * radar_configs.chirps_per_frame
                   * sizeof(float32_t);
    debug_uart_write_raw(sync, 4);
    debug_uart_write_raw((const uint8_t *)radar_rx2_f32, bytes);
    debug_uart_write_raw((const uint8_t *)radar_rx3_f32, bytes);
    return;
  #endif

  subtract_chirp_mean_f32(radar_rx2_f32, radar_configs.samples_per_chirp, radar_configs.chirps_per_frame);
  subtract_chirp_mean_f32(radar_rx3_f32, radar_configs.samples_per_chirp, radar_configs.chirps_per_frame);

  ifx_range_fft_f32(radar_rx2_f32, range2, true, win_range, radar_configs.samples_per_chirp, radar_configs.chirps_per_frame);
  ifx_doppler_cfft_f32(range2, doppler2, true, win_range, radar_configs.samples_per_chirp/2, radar_configs.chirps_per_frame);
  arm_cmplx_mag_f32((float32_t*)doppler2, radar_rx2_f32, radar_configs.samples_per_chirp/2*radar_configs.chirps_per_frame);

  ifx_range_fft_f32(radar_rx3_f32, range3, true, win_range, radar_configs.samples_per_chirp, radar_configs.chirps_per_frame);
  ifx_doppler_cfft_f32(range3, doppler3, true, win_range, radar_configs.samples_per_chirp/2, radar_configs.chirps_per_frame);
  arm_cmplx_mag_f32((float32_t*)doppler3, radar_rx3_f32, radar_configs.samples_per_chirp/2*radar_configs.chirps_per_frame);

  //output fft data in binary over uart
  #ifdef FRAME_DUMP
    static const uint8_t sync[4] = {'F', 'D', 'M', 'P'};
    uint32_t bytes = (radar_configs.samples_per_chirp / 2U)
                  * radar_configs.chirps_per_frame
                  * sizeof(cfloat32_t);
    debug_uart_write_raw(sync, 4);
    debug_uart_write_raw((const uint8_t *)doppler2, bytes);
    debug_uart_write_raw((const uint8_t *)doppler3, bytes);
    return;
  #endif


  // doppler2 and doppler3 arrays are global (static) arrays -> are already available in the function
  compute_positions(radar_configs, radar_rx2_f32);

  total_time_elapsed += (ms_timer_now() - t0_ms);
  processed_frames++;

  if(heatmap_timer_cb == 1U)
  {
    heatmap_timer_cb = 0U;
    //scaleHeatmap();
    printHeatmap();
    clearHeatmap();

    // print timing
    printf("total processing time (for %d ms window): %ld ms\n", HEATMAP_TIME_STEPS_MS, total_time_elapsed);
    printf("processed frames: %ld - avg. time per frame: %.2f\n", processed_frames, (float32_t) total_time_elapsed / processed_frames);
    processed_frames = 0U;
    total_time_elapsed = 0U;
  }
}