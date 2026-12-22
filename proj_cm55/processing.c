#include "processing.h"


static cfloat32_t* range2; //pointer to array after first fft
static cfloat32_t* doppler2; //pointer to array after second fft
static cfloat32_t* range3; //pointer to array after first fft
static cfloat32_t* doppler3; //pointer to array after second fft

static float32_t win_range[P1_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP];

// #define MEASURE_TIME

#define RAW_DUMP //dumps raw radar data in binary over uart
// #define FRAME_DUMP //dumps entire frame in binary over uart
// #define MAX_PRINT //prints detected peaks in ascii over uart 

#include "cybsp.h"

static void debug_uart_write_raw(const uint8_t *data, uint32_t len)
{
    Cy_SCB_UART_PutArrayBlocking(CYBSP_DEBUG_UART_HW, (void *)data, len);
}

#ifdef MEASURE_TIME
typedef void (*ms_timer_cb_t)(uint32_t elapsed_ms);
static volatile uint32_t g_ms_ticks = 0U;
static volatile bool g_ms_flag = false;
static ms_timer_cb_t g_ms_callback = 0;

void SysTick_Handler(void)
{
    g_ms_ticks++;
    g_ms_flag = true;

    if (g_ms_callback != 0) {
        g_ms_callback(g_ms_ticks);
    }
}

bool ms_timer_init_systick(uint32_t cpu_hz, ms_timer_cb_t cb)
{
    if (cpu_hz < 1000U) {
        return false;
    }

    g_ms_ticks = 0U;
    g_ms_flag = false;
    g_ms_callback = cb;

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
#endif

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
  range2 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t)); //TODO: MOVE TO FASTER MEMORY
  range3 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t)); //TODO: MOVE TO FASTER MEMORY
  doppler2 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));
  doppler3 = calloc(radar_configs.num_samples_per_frame, sizeof(cfloat32_t));

  ifx_window_hamming_f32(win_range, radar_configs.samples_per_chirp);
#ifdef MEASURE_TIME
  ms_timer_init_systick(200000000, NULL);
#endif
}


static void compute_positions(struct radar_config radar_configs, float32_t* radar_rx2_f32)
{
  const uint32_t n_range = radar_configs.samples_per_chirp / 2U;
  const uint32_t n_doppler = radar_configs.chirps_per_frame;
  const float delta_r = 3.0e8f / (2.0f * (P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ - P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ)); /* 0.0375 m for 4 GHz */
  const float thresh = 700.0f; /* tune to your magnitude scale */

  const float c = 3.0e8f;
  const float f_center = 0.5f * (P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ + P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ);
  const float lambda = c / f_center;          /* ~5 mm at 60 GHz */
  const float d_ant = lambda * 0.5f;          /* ~2.5 mm spacing (half-wavelength) */
  const float phase_offset = 0.0f;            /* calibrate later with target at 0 deg */
  const float rad_to_deg = 180.0f / 3.14159265f;
  float32_t max;
  uint32_t idx_max;

  for (uint32_t r = 1U; r < n_range; r++) 
  {
    max = 0;
    for (uint32_t d = 1U; d < n_doppler; d++) {
      uint32_t idx = r * n_doppler + d;
      if(radar_rx2_f32[idx] > max)
      {
        max = radar_rx2_f32[idx];
        idx_max = idx;
      }
    }
    if (max > thresh) {
      /* Complex interleaved data: real at 2*idx, imag at 2*idx + 1 */
      float re2 = ((float32_t *)doppler2)[2U * idx_max];
      float im2 = ((float32_t *)doppler2)[2U * idx_max + 1U];
      float re3 = ((float32_t *)doppler3)[2U * idx_max];
      float im3 = ((float32_t *)doppler3)[2U * idx_max + 1U];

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
      float theta_deg = theta_rad * rad_to_deg;

      float dist_m = (float)r * delta_r;
      float x = dist_m * sinf(theta_rad);   /* left / right */
      float y = dist_m * cosf(theta_rad);   /* forward */

      printf("x=%.2f, y=%.2f\n", x, y);
      //printf("dist=%.2fm  angle=%.1fdeg  (x=%.2f, y=%.2f)\n",
      //       dist_m, theta_deg, x, y);
    }
  }

}

// ATTENTION! radar_rxN are initialized and written in the calling function, might be NULL if not used!!!
void process_radar(float32_t* radar_rx1, float32_t* radar_rx2_f32, float32_t* radar_rx3_f32, struct radar_config radar_configs)
{
  // printf("Start Proc\n");
  #ifdef MEASURE_TIME
    uint32_t t0_ms = ms_timer_now();
  #endif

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


  #ifdef MAX_PRINT
    // doppler2 and doppler3 arrays are global (static) arrays -> are already available in the function
    compute_positions(radar_configs, radar_rx2_f32);
  #endif

#ifdef MEASURE_TIME
  const uint32_t elapsed_ms = ms_timer_now() - t0_ms;
  printf("processing time: %ld ms\n", elapsed_ms);  
#endif
}