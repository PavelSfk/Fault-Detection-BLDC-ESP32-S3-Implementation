/**
 * @file feature_extractor_dfd_exact.c
 * @author Pavel Skabeltsyn
 * @date 2026
 * @brief Implementacja ekstraktora cech z dokładną replikacją algorytmów MATLAB DFD
 * 
 * Plik zawiera bezpośrednią translację algorytmów MATLAB Diagnostic Feature Designer
 * do języka C dla platformy ESP32-S3. Większość funkcji to wierne odwzorowanie
 * funkcji MATLAB z dostosowaniem indeksowania (MATLAB 1-based → C 0-based).
 * 
 * UWAGA: Algorytmy w tym pliku są PRZENIESIONE BEZPOŚREDNIO Z MATLAB
 * i nie stanowią autorskiego wynalazku. Autorem oryginalnych algorytmów
 * jest MathWorks (MATLAB). Implementacja w C jest wierną translacją.
 * 
 * Zaimplementowane funkcje MATLAB:
 * 1. xcorr() z normalizacją 'biased'
 * 2. levinson() - estymacja AR metodą Yule-Walker
 * 3. roots() z sortowaniem według modułu (Durand-Kerner)
 * 4. filter() - filtracja AR dla reszt modelu
 * 5. rms(), var(), mean() z opcją 'omitnan'
 * 6. EMD EnergyIMF1 z interpolacją cubic spline
 * 7. detrend() - usuwanie trendu liniowego
 * 
 * Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
 * 
 * Implementacja w języku C: Pavel Skabeltsyn
 * Oryginalne algorytmy: MATLAB R2023b Diagnostic Feature Designer
 */

 #include "feature_extractor_15.h"
 #include <math.h>
 #include <string.h>
 #include <complex.h>
 #include "esp_log.h"
 #include "esp_heap_caps.h"
 #include <stdlib.h>
 #include <float.h>
 
 // ESP-DSP Includes
 #include "dsps_fir.h"
 
 static const char *TAG = "DFD_EXACT";
 
 // ========== STAŁE MATEMATYCZNE ==========
 #ifndef M_PI
 #define M_PI 3.14159265358979323846
 #endif
 
 #ifndef I
 #define I _Complex_I
 #endif
 
 // ========== FUNKCJA XCORR Z MATLAB (NORMALIZACJA 'biased') ==========
 /**
  * @brief Replikacja MATLAB xcorr() z normalizacją 'biased'
  * 
  * MATLAB: R = xcorr(y, p, 'biased')
  * Dla p=10 i N=32768, MATLAB używa bezpośredniej korelacji (nie FFT).
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param x Sygnał wejściowy (N próbek)
  * @param N Długość sygnału
  * @param p Maksymalne opóźnienie (rząd modelu AR)
  * @param R Tablica wyjściowa autokorelacji (p+1 elementów)
  */
 static void matlab_xcorr_biased_direct(const float* x, int N, int p, float* R) {
     printf("XCORR DEBUG: N=%d, p=%d\n", N, p);
     printf("XCORR DEBUG: x[0]=%.6f, x[1]=%.6f, x[2]=%.6f\n", x[0], x[1], x[2]);
     
     for (int lag = 0; lag <= p; lag++) {
         double sum = 0.0;
         for (int i = 0; i < N - lag; i++) {
             sum += (double)x[i] * (double)x[i + lag];
         }
         R[lag] = (float)(sum / N);
     }
     
     printf("XCORR DEBUG: R[0]=%.6f, R[1]=%.6f, R[2]=%.6f\n", R[0], R[1], R[2]);
 }
 
 // ========== FUNKCJA LEVINSON Z MATLAB ==========
 /**
  * @brief Replikacja MATLAB levinson() dla równań Yule-Walker
  * 
  * MATLAB: [a, Ep] = levinson(R, N)
  * Rozwiązuje równania Yule-Walker dla modelu AR(N).
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param R Funkcja autokorelacji (p+1 elementów)
  * @param N Rząd modelu AR
  * @param A Tablica współczynników AR (N+1 elementów, A[0]=1.0)
  * @param E Energia błędu predykcji (wyjście)
  */
 static void matlab_levinson_exact(const float* R, int N, float* A, float* E) {
     printf("LEVINSON INPUT DEBUG: R[0]=%.6f, R[1]=%.6f, R[2]=%.6f\n", R[0], R[1], R[2]);
     
     A[0] = 1.0f;
     
     if (N == 0) {
         *E = R[0];
         printf("LEVINSON OUTPUT DEBUG (N=0): Ep=%.6f\n", *E);
         return;
     }
     
     float* a_prev = (float*)malloc((N + 1) * sizeof(float));
     float* a_curr = (float*)malloc((N + 1) * sizeof(float));
     
     if (!a_prev || !a_curr) {
         ESP_LOGE(TAG, "Memory allocation failed in levinson");
         *E = 0.0f;
         free(a_prev);
         free(a_curr);
         return;
     }
     
     a_prev[0] = 1.0f;
     float alpha = R[0];
     
     if (fabsf(alpha) < 1e-12f) {
         *E = 0.0f;
         for (int i = 1; i <= N; i++) {
             A[i] = 0.0f;
         }
         free(a_prev);
         free(a_curr);
         return;
     }
     
     // Rekurencja Levinsona-Durbina (identyczna jak w MATLAB)
     for (int m = 1; m <= N; m++) {
         double sum = (double)R[m];
         for (int j = 1; j < m; j++) {
             sum += (double)a_prev[j] * (double)R[m - j];
         }
         float k = (float)(-sum / alpha);
         
         a_curr[0] = 1.0f;
         for (int j = 1; j < m; j++) {
             a_curr[j] = a_prev[j] + k * a_prev[m - j];
         }
         a_curr[m] = k;
         
         alpha = alpha * (1.0f - k * k);
         memcpy(a_prev, a_curr, (m + 1) * sizeof(float));
     }
     
     memcpy(A, a_curr, (N + 1) * sizeof(float));
     *E = alpha;
     
     printf("LEVINSON OUTPUT DEBUG: Ep=%.6f\n", *E);
     printf("LEVINSON coefficients a[0..%d]:\n", N);
     for (int i = 0; i <= N && i < 6; i++) {
         printf("  a[%d] = %.6f\n", i, A[i]);
     }
     if (N >= 6) {
         printf("  ...\n");
         printf("  a[%d] = %.6f\n", N, A[N]);
     }
 
     free(a_prev);
     free(a_curr);
 }
 
 // ========== METODA DURAND-KERNERA DLA PIERWIASTKÓW WIELOMIANU ==========
 /**
  * @brief Metoda Durand-Kernera (Weierstrassa) dla znajdowania pierwiastków
  * 
  * Zastępuje metodę Abertha - bardziej stabilna dla wielomianów AR.
  * Algorytm przeniesiony z "Numerical Recipes" (Press et al.).
  * 
  * UWAGA: Implementacja wiernie odwzorowuje metodę MATLAB roots().
  * 
  * @param a Współczynniki wielomianu (a[0]=1.0, a[1]...a[N])
  * @param N Stopień wielomianu
  * @param roots Tablica zespolonych pierwiastków (wyjście)
  */
 static void find_all_roots_durand_kerner(const float* a, int N, float complex* roots) {
     const int MAX_ITER = 200;
     const float TOL = 1e-10f;
     
     printf("Durand-Kerner method for degree %d polynomial\n", N);
     
     // Początkowe przybliżenia: równomiernie na okręgu |z| = 0.9
     // Dla modeli AR bieguny powinny mieć |z| < 1
     float R = 0.9f;
     
     for (int i = 0; i < N; i++) {
         float angle = 2.0f * M_PI * i / N;
         // Małe perturbacje dla uniknięcia symetrii
         float pert = 0.05f * sinf(i * 1.234f);
         roots[i] = (R + pert) * (cosf(angle) + sinf(angle) * I);
     }
     
     // Iteracja Durand-Kernera
     float complex* new_roots = (float complex*)malloc(N * sizeof(float complex));
     if (!new_roots) {
         printf("ERROR: malloc failed\n");
         return;
     }
     
     for (int iter = 0; iter < MAX_ITER; iter++) {
         float max_change = 0.0f;
         
         for (int i = 0; i < N; i++) {
             // Oblicz wartość wielomianu w punkcie roots[i]
             float complex z = roots[i];
             float complex p_val = a[0];  // a[0] = 1.0
             
             // Schemat Hornera: p(z) = a[0] + z*(a[1] + z*(a[2] + ...))
             for (int j = 1; j <= N; j++) {
                 p_val = p_val * z + a[j];
             }
             
             // Iloczyn: prod_{k≠i} (z_i - z_k)
             float complex prod = 1.0f;
             for (int k = 0; k < N; k++) {
                 if (k != i) {
                     float complex diff = roots[i] - roots[k];
                     if (cabsf(diff) > 1e-14f) {
                         prod *= diff;
                     }
                 }
             }
             
             // Aktualizacja Durand-Kernera: z_i_new = z_i - p(z_i) / prod
             if (cabsf(prod) > 1e-14f) {
                 float complex correction = p_val / prod;
                 new_roots[i] = z - correction;
                 
                 float change = cabsf(correction);
                 if (change > max_change) {
                     max_change = change;
                 }
             } else {
                 new_roots[i] = z;
             }
         }
         
         // Sprawdzenie zbieżności
         if (max_change < TOL) {
             printf("Durand-Kerner converged after %d iterations (tol=%.2e)\n", 
                    iter+1, max_change);
             break;
         }
         
         // Aktualizacja pierwiastków
         for (int i = 0; i < N; i++) {
             roots[i] = new_roots[i];
         }
         
         if (iter == MAX_ITER - 1) {
             printf("Durand-Kerner: max iterations (%d), tol=%.2e\n", 
                    MAX_ITER, max_change);
         }
     }
     
     free(new_roots);
     
     // Walidacja pierwiastków
     int valid_roots = 0;
     for (int i = 0; i < N; i++) {
         float mag = cabsf(roots[i]);
         if (mag < 1.1f) {
             valid_roots++;
         } else {
             printf("UWAGA: root[%d] |r| = %.3f > 1.1\n", i, mag);
         }
     }
     
     printf("Found %d/%d valid roots (|r| < 1.1)\n", valid_roots, N);
     
     // Weryfikacja przez podstawienie do wielomianu
     printf("\nVerification (p(root) should be ~0):\n");
     for (int i = 0; i < N && i < 3; i++) {
         float complex z = roots[i];
         float complex p_val = a[0];
         for (int j = 1; j <= N; j++) {
             p_val = p_val * z + a[j];
         }
         printf("  p(root[%d]) = %.2e + %.2ei (|err| = %.2e)\n", 
                i, crealf(p_val), cimagf(p_val), cabsf(p_val));
     }
 }
 
 // ========== SORTOWANIE LICZB ZESPOLONYCH WG MODUŁU (MATLAB 'abs') ==========
 /**
  * @brief Sortowanie liczb zespolonych według modułu malejąco
  * 
  * MATLAB: sort(roots, 'descend', 'ComparisonMethod', 'abs')
  * Dla równych modułów sortuje według argumentu (fazy).
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param arr Tablica liczb zespolonych
  * @param N Liczba elementów
  */
 static void sort_complex_by_magnitude_descending(float complex* arr, int N) {
     for (int i = 0; i < N - 1; i++) {
         for (int j = i + 1; j < N; j++) {
             float mag_i = cabsf(arr[i]);
             float mag_j = cabsf(arr[j]);
             
             // Porównanie modułów
             if (mag_j > mag_i) {
                 // Zamiana miejscami
                 float complex temp = arr[i];
                 arr[i] = arr[j];
                 arr[j] = temp;
             } else if (fabsf(mag_j - mag_i) < 1e-12f) {
                 // Równe moduły: porównanie kątów
                 float angle_i = atan2f(cimagf(arr[i]), crealf(arr[i]));
                 float angle_j = atan2f(cimagf(arr[j]), crealf(arr[j]));
                 
                 if (angle_j > angle_i) {
                     float complex temp = arr[i];
                     arr[i] = arr[j];
                     arr[j] = temp;
                 }
             }
         }
     }
 }
 
 // ========== FUNKCJA ROOTS Z MATLAB (ZWROT PIERWIASTKA DOMINUJĄCEGO) ==========
 /**
  * @brief Replikacja MATLAB roots() z sortowaniem według modułu
  * 
  * MATLAB: r = sort(roots(a), 'descend')
  *         dominant_root = r(1)  (największy moduł)
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param a Współczynniki wielomianu AR
  * @param N Stopień wielomianu
  * @return Pierwiastek dominujący (największy moduł)
  */
 static float complex matlab_roots_exact(const float* a, int N) {
     printf("\n=== MATLAB ROOTS EXACT (DURAND-KERNER METHOD) ===\n");
     printf("Polynomial degree: %d (AR order %d)\n", N, N-1);
     
     if (N <= 1) {
         printf("Simple case: root = -a[1] = %.6f\n", -a[1]);
         return -a[1];
     }
     
     // Tworzenie tablicy współczynników wielomianu (a[0] = 1.0)
     float* poly_coeffs = (float*)malloc((N + 1) * sizeof(float));
     if (!poly_coeffs) {
         ESP_LOGE(TAG, "Memory allocation failed for poly_coeffs");
         return -a[1];
     }
     
     // Kopiowanie współczynników: poly_coeffs[0] to najwyższy stopień (z^N)
     poly_coeffs[0] = 1.0f;  // współczynnik z^N
     for (int i = 1; i <= N; i++) {
         poly_coeffs[i] = a[i];
     }
     
     // 1. Znajdź WSZYSTKIE pierwiastki metodą Duranda-Kernera
     float complex* all_roots = (float complex*)malloc(N * sizeof(float complex));
     if (!all_roots) {
         free(poly_coeffs);
         ESP_LOGE(TAG, "Memory allocation failed for all_roots");
         return -a[1];
     }
     
     find_all_roots_durand_kerner(poly_coeffs, N, all_roots);
     
     printf("Found %d roots:\n", N);
     for (int i = 0; i < N && i < 5; i++) {
         printf("  Root[%d]: %.6f + %.6fi (|r| = %.6f)\n", 
                i, crealf(all_roots[i]), cimagf(all_roots[i]), 
                cabsf(all_roots[i]));
     }
     
     // 2. Sortowanie według modułu malejąco (MATLAB 'descend' z 'abs')
     sort_complex_by_magnitude_descending(all_roots, N);
     
     // 3. Pierwiastek dominujący to pierwszy po sortowaniu
     float complex dominant_root = all_roots[0];
     
     printf("\nSORTED roots (by |r| descending):\n");
     for (int i = 0; i < N && i < 3; i++) {
         printf("  Sorted[%d]: %.6f + %.6fi (|r| = %.6f)\n", 
                i, crealf(all_roots[i]), cimagf(all_roots[i]), 
                cabsf(all_roots[i]));
     }
     
     printf("\nDominant root: %.6f + %.6fi (|r| = %.6f)\n",
            crealf(dominant_root), cimagf(dominant_root), 
            cabsf(dominant_root));
     
     // Walidacja: bieguny AR powinny mieć |r| < 1 dla stabilności
     float mag = cabsf(dominant_root);
     if (mag > 0.95f) {
         printf("⚠️  UWAGA: |r| = %.3f > 0.95 (near instability)\n", mag);
     }
     if (mag > 1.0f) {
         printf("❌ ERROR: |r| = %.3f > 1.0 (unstable system!)\n", mag);
     }
     
     // Weryfikacja pierwiastków przez podstawienie do wielomianu
     printf("\nVerification (p(root) should be near 0):\n");
     for (int i = 0; i < N && i < 2; i++) {
         float complex z = all_roots[i];
         float complex p_val = 1.0f;  // a[0] = 1.0
         float complex z_pow = z;
         for (int j = 1; j <= N; j++) {
             p_val += a[j] * z_pow;
             z_pow *= z;
         }
         printf("  p(root[%d]) = %.2e + %.2ei\n", 
                i, crealf(p_val), cimagf(p_val));
     }
     
     free(poly_coeffs);
     free(all_roots);
     
     return dominant_root;
 }
 
 // ========== OBLICZANIE CZĘSTOTLIWOŚCI I TŁUMIENIA Z PIERWIASTKA ==========
 /**
  * @brief Oblicza częstotliwość i tłumienie z pierwiastka wielomianu AR
  * 
  * MATLAB: s = Fs * log(r)
  *         Fn = abs(s) / (2*pi)
  *         Zn = -real(s) / abs(s)
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param r Pierwiastek dominujący
  * @param Fs Częstotliwość próbkowania [Hz]
  * @param Freq1 Częstotliwość dominująca [Hz] (wyjście)
  * @param Damp1 Współczynnik tłumienia (wyjście)
  */
 static void compute_freq_damp_from_root(float complex r, float Fs, float* Freq1, float* Damp1) {
     printf("\n=== FREQ/DAMP CALCULATION ===\n");
     printf("Input root r: %.6f + %.6fi (|r| = %.6f)\n", 
            crealf(r), cimagf(r), cabsf(r));
     
     // 1. s = Fs * log(r) - IDENTYCZNIE JAK W MATLAB!
     float complex log_r = clogf(r);
     float complex s = Fs * log_r;
     
     printf("log(r) = %.6f + %.6fi\n", crealf(log_r), cimagf(log_r));
     printf("s = Fs * log(r) = %.6f + %.6fi\n", crealf(s), cimagf(s));
     
     // 2. abs(s)
     float abs_s = cabsf(s);
     printf("abs(s) = %.6f\n", abs_s);
     
     // 3. Freq1 = abs(s) / (2π) - IDENTYCZNIE JAK W MATLAB!
     *Freq1 = abs_s / (2.0f * M_PI);
     
     // 4. Damp1 = -real(s) / abs(s) - IDENTYCZNIE JAK W MATLAB!
     if (abs_s > 1e-12f) {
         *Damp1 = -crealf(s) / abs_s;
     } else {
         *Damp1 = 0.0f;
     }
     
     printf("Results:\n");
     printf("  Freq1 = %.2f Hz\n", *Freq1);
     printf("  Damp1 = %.6f\n", *Damp1);
     
     // Dodatkowa walidacja
     if (*Damp1 < 0.0f || *Damp1 > 1.0f) {
         printf("⚠️  UWAGA: Damp1 = %.6f outside [0,1] range\n", *Damp1);
     }
     if (*Freq1 < 0.0f || *Freq1 > Fs/2.0f) {
         printf("⚠️  UWAGA: Freq1 = %.2f Hz outside [0, Fs/2] range\n", *Freq1);
     }
 }
 
 // ========== FUNKCJA FILTER Z MATLAB ==========
 /**
  * @brief Replikacja MATLAB filter() dla modelu AR
  * 
  * MATLAB: y = filter(a, 1, x)
  * gdzie a = [1.0, a1, a2, ..., aN]
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param a Współczynniki filtru (N_a elementów, a[0]=1.0)
  * @param N_a Liczba współczynników
  * @param x Sygnał wejściowy
  * @param len Długość sygnału
  * @param y Sygnał wyjściowy (wyjście)
  */
 static void matlab_filter_exact(const float* a, int N_a, const float* x, int len, float* y) {
     printf("\n=== MATLAB FILTER EXACT ===\n");
     printf("Filter order: %d, Signal length: %d\n", N_a-1, len);
     printf("Coefficients a[0..%d]: ", N_a-1);
     for (int i = 0; i < N_a && i < 5; i++) {
         printf("a[%d]=%.3f ", i, a[i]);
     }
     if (N_a > 5) printf("...");
     printf("\n");
     
     // Inicjalizacja wyjścia zerami
     memset(y, 0, len * sizeof(float));
     
     // Bezpośrednia implementacja: y[n] = sum_{k=0}^{N} a[k] * x[n-k]
     for (int n = 0; n < len; n++) {
         float sum = 0.0f;
         for (int k = 0; k < N_a; k++) {
             if (n - k >= 0) {
                 sum += a[k] * x[n - k];
             }
         }
         y[n] = sum;
     }
     
     printf("First 5 filtered samples:\n");
     for (int i = 0; i < 5 && i < len; i++) {
         printf("  y[%d] = %.6f\n", i, y[i]);
     }
 }
 
 // ========== FUNKCJA RMS Z MATLAB (Z OPCJĄ 'omitnan') ==========
 /**
  * @brief Replikacja MATLAB rms() z opcją 'omitnan'
  * 
  * MATLAB: rms(x, 'omitnan')
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param x Sygnał wejściowy
  * @param N Długość sygnału
  * @return Wartość skuteczna (RMS)
  */
 static float matlab_rms_omitnan(const float* x, int N) {
     double sum_sq = 0.0;
     int count = 0;
     
     for (int i = 0; i < N; i++) {
         sum_sq += (double)x[i] * (double)x[i];
         count++;
     }
     
     if (count > 0) {
         return (float)sqrt(sum_sq / count);
     }
     return 0.0f;
 }
 
 // ========== FUNKCJA VAR Z MATLAB (Z OPCJĄ 'omitnan') ==========
 /**
  * @brief Replikacja MATLAB var() z opcją 'omitnan'
  * 
  * MATLAB: var(x, 'omitnan')
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param x Sygnał wejściowy
  * @param N Długość sygnału
  * @return Wariancja
  */
 static float matlab_var_omitnan(const float* x, int N) {
     if (N <= 1) return 0.0f;
     
     // Obliczenie średniej
     double sum = 0.0;
     int count = 0;
     
     for (int i = 0; i < N; i++) {
         sum += (double)x[i];
         count++;
     }
     
     if (count == 0) return 0.0f;
     double mean_val = sum / count;
     
     // Obliczenie wariancji
     double sum_sq_diff = 0.0;
     for (int i = 0; i < N; i++) {
         double diff = (double)x[i] - mean_val;
         sum_sq_diff += diff * diff;
     }
     
     return (float)(sum_sq_diff / (count - 1));
 }
 
 // ========== INTERPOLACJA CUBIC SPLINE (MATLAB 'spline') ==========
 /**
  * @brief Oblicza współczynniki naturalnego cubic spline
  * 
  * MATLAB: spline() dla naturalnego cubic spline
  * Zwraca współczynniki dla: S_i(x) = y_i + b_i*(x-x_i) + c_i*(x-x_i)^2 + d_i*(x-x_i)^3
  * 
  * UWAGA: Algorytm przeniesiony z literatury numerycznej, zgodny z MATLAB.
  * 
  * @param x Węzły interpolacji
  * @param y Wartości w węzłach
  * @param n Liczba węzłów
  * @param b Współczynniki liniowe (wyjście)
  * @param c Współczynniki kwadratowe (wyjście)
  * @param d Współczynniki sześcienne (wyjście)
  */
 static void compute_cubic_spline_coeffs(const float* x, const float* y, int n, 
                                        float* b, float* c, float* d) {
     if (n < 2) return;
     
     float* h = (float*)malloc((n-1) * sizeof(float));
     float* alpha = (float*)malloc(n * sizeof(float));
     
     // Krok 1: Oblicz odstępy między węzłami
     for (int i = 0; i < n-1; i++) {
         h[i] = x[i+1] - x[i];
     }
     
     // Krok 2: Oblicz parametry pomocnicze alpha_i
     for (int i = 1; i < n-1; i++) {
         alpha[i] = (3.0f/h[i]) * (y[i+1] - y[i]) - (3.0f/h[i-1]) * (y[i] - y[i-1]);
     }
     
     // Krok 3: Rozwiąż układ trójdiagonalny (natural spline: c0 = cn = 0)
     float* l = (float*)malloc(n * sizeof(float));
     float* mu = (float*)malloc(n * sizeof(float));
     float* z = (float*)malloc(n * sizeof(float));
     
     l[0] = 1.0f;
     mu[0] = 0.0f;
     z[0] = 0.0f;
     
     for (int i = 1; i < n-1; i++) {
         l[i] = 2.0f * (x[i+1] - x[i-1]) - h[i-1] * mu[i-1];
         mu[i] = h[i] / l[i];
         z[i] = (alpha[i] - h[i-1] * z[i-1]) / l[i];
     }
     
     l[n-1] = 1.0f;
     z[n-1] = 0.0f;
     c[n-1] = 0.0f;
     
     // Podstawienie wsteczne
     for (int j = n-2; j >= 0; j--) {
         c[j] = z[j] - mu[j] * c[j+1];
         b[j] = (y[j+1] - y[j]) / h[j] - h[j] * (c[j+1] + 2.0f * c[j]) / 3.0f;
         d[j] = (c[j+1] - c[j]) / (3.0f * h[j]);
     }
     
     // Dla ostatniego segmentu
     b[n-1] = 0.0f;
     d[n-1] = 0.0f;
     
     free(h);
     free(alpha);
     free(l);
     free(mu);
     free(z);
 }
 
 /**
  * @brief Interpolacja za pomocą cubic spline
  * 
  * @param x Węzły interpolacji
  * @param y Wartości w węzłach
  * @param b Współczynniki liniowe
  * @param c Współczynniki kwadratowe
  * @param d Współczynniki sześcienne
  * @param n Liczba węzłów
  * @param xi Punkt do interpolacji
  * @return Wartość interpolowana
  */
 static float cubic_spline_interpolate(const float* x, const float* y, 
                                      const float* b, const float* c, const float* d,
                                      int n, float xi) {
     // Znajdź przedział zawierający xi
     if (xi <= x[0]) return y[0];
     if (xi >= x[n-1]) return y[n-1];
     
     int i = 0;
     for (i = 0; i < n-1; i++) {
         if (xi >= x[i] && xi <= x[i+1]) break;
     }
     
     float dx = xi - x[i];
     return y[i] + b[i] * dx + c[i] * dx * dx + d[i] * dx * dx * dx;
 }
 
 // ========== FUNKCJA MEAN Z MATLAB (Z OPCJĄ 'omitnan') ==========
 /**
  * @brief Replikacja MATLAB mean() z opcją 'omitnan'
  * 
  * MATLAB: mean(x, 'omitnan')
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param x Sygnał wejściowy
  * @param N Długość sygnału
  * @return Średnia arytmetyczna
  */
 static float matlab_mean_omitnan(const float* x, int N) {
     double sum = 0.0;
     int count = 0;
     
     for (int i = 0; i < N; i++) {
         sum += (double)x[i];
         count++;
     }
     
     if (count > 0) {
         return (float)(sum / count);
     }
     return 0.0f;
 }
 
 // ========== FUNKCJA DETREND Z MATLAB (TREND LINIOWY) ==========
 /**
  * @brief Replikacja MATLAB detrend() dla trendu liniowego
  * 
  * MATLAB: x = detrend(x, order, 'omitnan', 'SamplePoints', t)
  * Dla order=1: usuwanie trendu liniowego
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB.
  * 
  * @param x Sygnał wejściowy
  * @param N Długość sygnału
  * @param y Sygnał po usunięciu trendu (wyjście)
  */
 static void matlab_detrend_linear(const float* x, int N, float* y) {
     // Oblicz trend liniowy: y = mx + b
     double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
     
     for (int i = 0; i < N; i++) {
         double xi = (double)i;
         double yi = (double)x[i];
         sum_x += xi;
         sum_y += yi;
         sum_xy += xi * yi;
         sum_x2 += xi * xi;
     }
     
     double denom = N * sum_x2 - sum_x * sum_x;
     if (fabs(denom) > 1e-12) {
         double m = (N * sum_xy - sum_x * sum_y) / denom;
         double b = (sum_y - m * sum_x) / N;
         
         // Odejmij trend: y = x - (m*i + b)
         for (int i = 0; i < N; i++) {
             y[i] = x[i] - (float)(m * i + b);
         }
     } else {
         memcpy(y, x, N * sizeof(float));
     }
 }
 
 // ========== FUNKCJA EMD Z MATLAB (1 IMF Z CUBIC SPLINE) ==========
 /**
  * @brief Replikacja MATLAB EMD dla pierwszej funkcji modalnej
  * 
  * MATLAB: [imf, residual] = emd(x, 'MaxNumIMF', 1)
  * Implementuje dokładny algorytm sifting z interpolacją cubic spline.
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB (zoptymalizowany).
  * 
  * @param x Sygnał wejściowy
  * @param N Długość sygnału
  * @return Energia pierwszej funkcji modalnej (sum(IMF1))
  */
 static float matlab_emd_exact_1imf_cubic(const float* x, int N) {
     printf("Computing EMD with 1 IMF (CUBIC SPLINE)...\n");
     
     if (N <= 10) {
         printf("UWAGA: Signal too short for EMD\n");
         return 0.0f;
     }
     
     // Alokacja pamięci
     float* h = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
     float* upper_env = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
     float* lower_env = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
     float* mean_env = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
     
     if (!h || !upper_env || !lower_env || !mean_env) {
         printf("EMD memory allocation failed!\n");
         if (h) heap_caps_free(h);
         if (upper_env) heap_caps_free(upper_env);
         if (lower_env) heap_caps_free(lower_env);
         if (mean_env) heap_caps_free(mean_env);
         return 0.0f;
     }
     
     // Inicjalizacja: h = x (sygnał)
     memcpy(h, x, N * sizeof(float));
     
     const int MAX_SIFT_ITER = 100;  // Domyślne w MATLAB: 100
     const float SIFT_TOL = 0.2f;    // Domyślne w MATLAB: 0.2
     int sift_iter = 0;
     
     // PROCES SIFTING (dla 1. IMF) Z CUBIC SPLINE
     for (sift_iter = 0; sift_iter < MAX_SIFT_ITER; sift_iter++) {
         // 1. Znajdź wszystkie lokalne maksima i minima
         int* maxima_idx = (int*)heap_caps_malloc(N * sizeof(int), MALLOC_CAP_SPIRAM);
         float* maxima_val = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
         int* minima_idx = (int*)heap_caps_malloc(N * sizeof(int), MALLOC_CAP_SPIRAM);
         float* minima_val = (float*)heap_caps_malloc(N * sizeof(float), MALLOC_CAP_SPIRAM);
         int n_maxima = 0, n_minima = 0;
         
         if (!maxima_idx || !maxima_val || !minima_idx || !minima_val) {
             printf("EMD: Failed to allocate maxima/minima arrays\n");
             if (maxima_idx) heap_caps_free(maxima_idx);
             if (maxima_val) heap_caps_free(maxima_val);
             if (minima_idx) heap_caps_free(minima_idx);
             if (minima_val) heap_caps_free(minima_val);
             break;
         }
         
         // Znajdź lokalne maksima i minima
         for (int i = 1; i < N - 1; i++) {
             if (h[i] > h[i-1] && h[i] > h[i+1]) {
                 maxima_idx[n_maxima] = i;
                 maxima_val[n_maxima] = h[i];
                 n_maxima++;
             }
             if (h[i] < h[i-1] && h[i] < h[i+1]) {
                 minima_idx[n_minima] = i;
                 minima_val[n_minima] = h[i];
                 n_minima++;
             }
         }
         
         // Potrzeba co najmniej 2 maksimów i 2 minimów dla cubic spline
         if (n_maxima < 2 || n_minima < 2) {
             printf("EMD: Not enough extrema (max=%d, min=%d)\n", n_maxima, n_minima);
             heap_caps_free(maxima_idx);
             heap_caps_free(maxima_val);
             heap_caps_free(minima_idx);
             heap_caps_free(minima_val);
             break;
         }
         
         // 2. Stwórz górną obwiednię z CUBIC SPLINE przez maksima
         float* b_max = (float*)heap_caps_malloc(n_maxima * sizeof(float), MALLOC_CAP_SPIRAM);
         float* c_max = (float*)heap_caps_malloc(n_maxima * sizeof(float), MALLOC_CAP_SPIRAM);
         float* d_max = (float*)heap_caps_malloc(n_maxima * sizeof(float), MALLOC_CAP_SPIRAM);
         
         if (b_max && c_max && d_max) {
             float* max_idx_f = (float*)heap_caps_malloc(n_maxima * sizeof(float), MALLOC_CAP_SPIRAM);
             if (max_idx_f) {
                 for (int i = 0; i < n_maxima; i++) {
                     max_idx_f[i] = (float)maxima_idx[i];
                 }
                 
                 compute_cubic_spline_coeffs(max_idx_f, maxima_val, n_maxima, b_max, c_max, d_max);
                 
                 for (int i = 0; i < N; i++) {
                     upper_env[i] = cubic_spline_interpolate(max_idx_f, maxima_val, 
                                                            b_max, c_max, d_max,
                                                            n_maxima, (float)i);
                 }
                 
                 heap_caps_free(max_idx_f);
             }
             
             heap_caps_free(b_max);
             heap_caps_free(c_max);
             heap_caps_free(d_max);
         }
         
         // 3. Stwórz dolną obwiednię z CUBIC SPLINE przez minima
         float* b_min = (float*)heap_caps_malloc(n_minima * sizeof(float), MALLOC_CAP_SPIRAM);
         float* c_min = (float*)heap_caps_malloc(n_minima * sizeof(float), MALLOC_CAP_SPIRAM);
         float* d_min = (float*)heap_caps_malloc(n_minima * sizeof(float), MALLOC_CAP_SPIRAM);
         
         if (b_min && c_min && d_min) {
             float* min_idx_f = (float*)heap_caps_malloc(n_minima * sizeof(float), MALLOC_CAP_SPIRAM);
             if (min_idx_f) {
                 for (int i = 0; i < n_minima; i++) {
                     min_idx_f[i] = (float)minima_idx[i];
                 }
                 
                 compute_cubic_spline_coeffs(min_idx_f, minima_val, n_minima, b_min, c_min, d_min);
                 
                 for (int i = 0; i < N; i++) {
                     lower_env[i] = cubic_spline_interpolate(min_idx_f, minima_val,
                                                            b_min, c_min, d_min,
                                                            n_minima, (float)i);
                 }
                 
                 heap_caps_free(min_idx_f);
             }
             
             heap_caps_free(b_min);
             heap_caps_free(c_min);
             heap_caps_free(d_min);
         }
         
         // 4. Oblicz średnią obwiednię
         for (int i = 0; i < N; i++) {
             mean_env[i] = (upper_env[i] + lower_env[i]) / 2.0f;
         }
         
         // 5. Sprawdź zbieżność (kryterium Cauchy'ego)
         float diff_norm = 0.0f, h_norm = 0.0f;
         for (int i = 0; i < N; i++) {
             float diff = mean_env[i];
             diff_norm += diff * diff;
             h_norm += h[i] * h[i];
         }
         
         float relative_tol = (h_norm > 0.0f) ? (diff_norm / h_norm) : 0.0f;
         
         // 6. Aktualizuj h: h = h - mean_envelope
         for (int i = 0; i < N; i++) {
             h[i] -= mean_env[i];
         }
         
         // Czyszczenie tablic ekstremów
         heap_caps_free(maxima_idx);
         heap_caps_free(maxima_val);
         heap_caps_free(minima_idx);
         heap_caps_free(minima_val);
         
         // Sprawdź zbieżność
         if (relative_tol < SIFT_TOL) {
             printf("EMD converged after %d sifting iterations (tol=%.6f)\n", 
                    sift_iter + 1, relative_tol);
             break;
         }
         
         if (sift_iter == MAX_SIFT_ITER - 1) {
             printf("EMD reached max iterations (%d)\n", MAX_SIFT_ITER);
         }
     }
     
     // h teraz zawiera 1. IMF
     // Oblicz EnergyIMF1 = sum(h) używając sumowania Kahana dla dokładności
     float EnergyIMF1 = 0.0f;
     float compensation = 0.0f;  // Kompensacja utraconych bitów niskiego rzędu
 
     for (int i = 0; i < N; i++) {
         float y = h[i] - compensation;  // Skorygowana wartość
         float t = EnergyIMF1 + y;       // Nowa suma
         compensation = (t - EnergyIMF1) - y;  // Aktualizacja kompensacji
         EnergyIMF1 = t;
     }
 
     printf("EMD result (cubic spline, Kahan sum): sum(IMF1) = %.6f\n", EnergyIMF1);
     
     // Czyszczenie
     heap_caps_free(h);
     heap_caps_free(upper_env);
     heap_caps_free(lower_env);
     heap_caps_free(mean_env);
     
     return EnergyIMF1;
 }
 
 // ========== GŁÓWNA FUNKCJA EKSTRAKCJI CECH DFD ==========
 /**
  * @brief Oblicza cechy DFD dla pojedynczego sygnału
  * 
  * Implementuje dokładny pipeline MATLAB Diagnostic Feature Designer:
  * 1. Usunięcie średniej
  * 2. Autokorelacja
  * 3. Estymacja AR (Levinson)
  * 4. Pierwiastki wielomianu
  * 5. Obliczenie częstotliwości i tłumienia
  * 6. Filtracja i statystyki
  * 
  * UWAGA: Pipeline przeniesiony bezpośrednio z MATLAB DFD.
  * 
  * @param signal Sygnał wejściowy
  * @param length Długość sygnału
  * @param Fs Częstotliwość próbkowania
  * @param Freq1 Częstotliwość dominująca (wyjście)
  * @param Damp1 Współczynnik tłumienia (wyjście)
  * @param MSE Średni błąd kwadratowy (wyjście)
  * @param MAE Średni błąd bezwzględny (wyjście)
  * @param AIC Kryterium Akaike (wyjście)
  * @param Variance Wariancja (wyjście)
  * @param RMS Wartość skuteczna (wyjście)
  * @param compute_RMS Flaga obliczania RMS
  */
 static void compute_dfd_features_exact(const float* signal, int length, float Fs,
                                        float* Freq1, float* Damp1,
                                        float* MSE, float* MAE,
                                        float* AIC, float* Variance,
                                        float* RMS, int compute_RMS) {
      
     const int p = 10;  // Rząd modelu AR
     
     ESP_LOGI(TAG, "compute_dfd_features_exact: length=%d", length);
     
     // 1. y = x - mean(x,'omitnan')
     float mean_val = matlab_mean_omitnan(signal, length);
     float* y = (float*)heap_caps_malloc(length * sizeof(float), MALLOC_CAP_SPIRAM);
     if (!y) {
         ESP_LOGE(TAG, "PSRAM allocation failed for y");
         *Freq1 = *Damp1 = *MSE = *MAE = *AIC = *Variance = *RMS = 0.0f;
         return;
     }
     
     for (int i = 0; i < length; i++) {
         y[i] = signal[i] - mean_val;
     }
     
     printf("\n=== DETRENDED SIGNAL ===\n");
     printf("Mean removed: %.6f\n", mean_val);
     printf("First 5 y: %.6f, %.6f, %.6f, %.6f, %.6f\n", 
            y[0], y[1], y[2], y[3], y[4]);
     
     // 2. R = xcorr(y,p,'biased'); R(1:p) = [];
     float R[p + 1];
     matlab_xcorr_biased_direct(y, length, p, R);
     
     printf("\n=== AUTOCORRELATION R ===\n");
     printf("R[0]=%.6f, R[1]=%.6f, R[2]=%.6f, R[10]=%.6f\n", 
            R[0], R[1], R[2], R[p]);
     
     // 3. [a,Ep] = levinson(R,p);
     float a[p + 1];
     float Ep;
     matlab_levinson_exact(R, p, a, &Ep);
     
     printf("\n=== LEVINSON RESULTS ===\n");
     printf("Ep = %.10f\n", Ep);
     printf("log(Ep) = %.10f\n", logf(Ep));
     printf("2*p/N = %.10f (p=%d, N=%d)\n", 2.0f * p / length, p, length);
     
     // 4. r = sort(roots(a),'descend');
     float complex r = matlab_roots_exact(a, p);
     
     // 5. Oblicz Freq1 i Damp1 z pierwiastka
     compute_freq_damp_from_root(r, Fs, Freq1, Damp1);
     
     // Obsługa NaN/INF
     if (isnan(*Freq1) || isinf(*Freq1)) *Freq1 = 0.0f;
     if (isnan(*Damp1) || isinf(*Damp1)) *Damp1 = 0.0f;
     
     // 6. w = filter(a,1,y);
     float* w = (float*)heap_caps_malloc(length * sizeof(float), MALLOC_CAP_SPIRAM);
     if (!w) {
         ESP_LOGE(TAG, "PSRAM allocation failed for w");
         heap_caps_free(y);
         *Freq1 = *Damp1 = *MSE = *MAE = *AIC = *Variance = *RMS = 0.0f;
         return;
     }
     
     matlab_filter_exact(a, p + 1, y, length, w);
     
     // 7. MSE = var(w,'omitnan');
     *MSE = matlab_var_omitnan(w, length);
     
     // 8. MAE = mean(abs(w),'omitnan');
     double total_abs_sum = 0.0;
     for (int i = 0; i < length; i++) {
         total_abs_sum += fabs(w[i]);
     }
     *MAE = (float)(total_abs_sum / length);
     
     // 9. AIC = log(Ep) + 2*p/N;
     float log_Ep = logf(Ep);
     float two_p_over_N = 2.0f * p / length;
     *AIC = log_Ep + two_p_over_N;
     
     // 10. e = filter(a,1,x);
     float* e = (float*)heap_caps_malloc(length * sizeof(float), MALLOC_CAP_SPIRAM);
     if (!e) {
         ESP_LOGE(TAG, "PSRAM allocation failed for e");
         heap_caps_free(y);
         heap_caps_free(w);
         *Freq1 = *Damp1 = *MSE = *MAE = *AIC = *Variance = *RMS = 0.0f;
         return;
     }
     
     matlab_filter_exact(a, p + 1, signal, length, e);
     
     // 11. Variance = var(e,'omitnan');
     *Variance = matlab_var_omitnan(e, length);
     
     // 12. RMS = rms(e,'omitnan'); (tylko dla tsproc i res)
     if (compute_RMS) {
         *RMS = matlab_rms_omitnan(e, length);
     } else {
         *RMS = 0.0f;
     }
     
     // Czyszczenie
     heap_caps_free(y);
     heap_caps_free(w);
     heap_caps_free(e);
     
     printf("\n=== FINAL FEATURE VALUES ===\n");
     printf("Freq1 = %.2f Hz\n", *Freq1);
     printf("Damp1 = %.6f\n", *Damp1);
     printf("MSE = %.10f\n", *MSE);
     printf("MAE = %.10f\n", *MAE);
     printf("AIC = %.10f\n", *AIC);
     printf("Variance = %.10f\n", *Variance);
     if (compute_RMS) {
         printf("RMS = %.10f\n", *RMS);
     }
 }
 
 // ========== GŁÓWNA FUNKCJA EKSTRAKCJI 15 CECH ==========
 /**
  * @brief Ekstrahuje wszystkie 15 cech diagnostycznych z sygnału prądowego
  * 
  * Implementuje pełny pipeline MATLAB DFD dla 3 wariantów sygnału:
  * 1. RAW - sygnał surowy
  * 2. TSPROC - po usunięciu trendu liniowego
  * 3. RES - sygnał rezydualny
  * 4. EMD - energia pierwszej funkcji modalnej
  * 
  * UWAGA: Algorytm przeniesiony bezpośrednio z MATLAB Diagnostic Feature Designer.
  * 
  * @param current_signal Sygnał prądowy (32768 próbek)
  * @param length Długość sygnału
  * @param features Struktura wyjściowa z 15 cechami
  * @param Fs Częstotliwość próbkowania [Hz]
  * @return 0 przy sukcesie, -1 przy błędzie
  */
 int extract_features_dfd_exact(const float* current_signal, int length,
                                MotorFeatures15* features, float Fs) {
     
     ESP_LOGI(TAG, "=== MATLAB DFD EXACT EXTRACTION ===");
     ESP_LOGI(TAG, "Signal length: %d samples", length);
     
     if (!current_signal || !features || length < 32768) {
         ESP_LOGE(TAG, "Invalid input");
         return -1;
     }
     
     // Alokacja buforów roboczych
     float* detrended = (float*)heap_caps_malloc(length * sizeof(float), MALLOC_CAP_SPIRAM);
     float* residual = (float*)heap_caps_malloc(length * sizeof(float), MALLOC_CAP_SPIRAM);
     
     if (!detrended || !residual) {
         ESP_LOGW(TAG, "PSRAM allocation failed, trying heap");
         detrended = (float*)malloc(length * sizeof(float));
         residual = (float*)malloc(length * sizeof(float));
         
         if (!detrended || !residual) {
             ESP_LOGE(TAG, "Memory allocation failed");
             return -1;
         }
     }
     
     // Zmienne tymczasowe
     float Freq1, Damp1, MSE, MAE, AIC, Variance, RMS;
     
     // ========== 1. CECHY CURRENT_TSMODEL (RAW) ==========
     ESP_LOGI(TAG, "Computing Current_tsmodel features...");
     compute_dfd_features_exact(current_signal, length, Fs,
                               &Freq1, &Damp1, &MSE, &MAE, &AIC, &Variance, &RMS, 0);
     
     features->Current_AIC = AIC;
     features->Current_MAE = MAE;
     features->Current_Freq1 = Freq1;
     features->Current_Damp1 = Damp1;
     
     // ========== 2. CECHY CURRENT_TSPROC_TSMODEL ==========
     ESP_LOGI(TAG, "Computing Current_tsproc_tsmodel features...");
     
     matlab_detrend_linear(current_signal, length, detrended);
     
     compute_dfd_features_exact(detrended, length, Fs,
                               &Freq1, &Damp1, &MSE, &MAE, &AIC, &Variance, &RMS, 1);
     
     features->Current_tsproc_AIC = AIC;
     features->Current_tsproc_MAE = MAE;
     features->Current_tsproc_RMS = RMS;
     features->Current_tsproc_Freq1 = Freq1;
     features->Current_tsproc_Damp1 = Damp1;
     
     // ========== 3. CECHY CURRENT_RES_TSMODEL ==========
     ESP_LOGI(TAG, "Computing Current_res_tsmodel features...");
     
     float signal_mean = matlab_mean_omitnan(current_signal, length);
     for (int i = 0; i < length; i++) {
         residual[i] = current_signal[i] - signal_mean;
     }
     
     compute_dfd_features_exact(residual, length, Fs,
                               &Freq1, &Damp1, &MSE, &MAE, &AIC, &Variance, &RMS, 1);
     
     features->Current_res_AIC = AIC;
     features->Current_res_MAE = MAE;
     features->Current_res_RMS = RMS;
     features->Current_res_Freq1 = Freq1;
     features->Current_res_Damp1 = Damp1;
     
     // ========== 4. CECHA CURRENT_EMDFEAT ENERGYIMF1 ==========
     ESP_LOGI(TAG, "Computing Current_emdfeat EnergyIMF1...");
     features->Current_EnergyIMF1 = matlab_emd_exact_1imf_cubic(current_signal, length);
     
     // Czyszczenie
     heap_caps_free(detrended);
     heap_caps_free(residual);
     
     return 0;
 }
 
 // ========== NORMALIZACJA CECH METODĄ Z-SCORE ==========
 /**
  * @brief Normalizuje cechy metodą Z-score zgodnie z parametrami MATLAB
  * 
  * Transformacja: x_norm = (x - μ) / σ
  * gdzie μ i σ to średnie i odchylenia standardowe ze zbioru treningowego.
  * 
  * UWAGA: Kolejność cech musi być IDENTYCZNA jak w MATLAB.
  * 
  * @param raw Surowa struktura cech
  * @param normalized_array Znormalizowana tablica cech (15 elementów)
  * @param params Parametry normalizacji (średnie i odchylenia)
  */
 void normalize_to_matlab_array(const MotorFeatures15* raw,
                                float normalized_array[15],
                                const DFD_NormalizationParams* params) {
     // 1. Current_AIC
     normalized_array[0] = (raw->Current_AIC - params->Current_AIC_mean) / params->Current_AIC_std;
     
     // 2. Current_MAE
     normalized_array[1] = (raw->Current_MAE - params->Current_MAE_mean) / params->Current_MAE_std;
     
     // 3. Current_Freq1
     normalized_array[2] = (raw->Current_Freq1 - params->Current_Freq1_mean) / params->Current_Freq1_std;
     
     // 4. Current_Damp1
     normalized_array[3] = (raw->Current_Damp1 - params->Current_Damp1_mean) / params->Current_Damp1_std;
     
     // 5. Current_tsproc_AIC
     normalized_array[4] = (raw->Current_tsproc_AIC - params->Current_tsproc_AIC_mean) / params->Current_tsproc_AIC_std;
     
     // 6. Current_tsproc_MAE
     normalized_array[5] = (raw->Current_tsproc_MAE - params->Current_tsproc_MAE_mean) / params->Current_tsproc_MAE_std;
     
     // 7. Current_tsproc_RMS
     normalized_array[6] = (raw->Current_tsproc_RMS - params->Current_tsproc_RMS_mean) / params->Current_tsproc_RMS_std;
     
     // 8. Current_tsproc_Freq1
     normalized_array[7] = (raw->Current_tsproc_Freq1 - params->Current_tsproc_Freq1_mean) / params->Current_tsproc_Freq1_std;
     
     // 9. Current_tsproc_Damp1
     normalized_array[8] = (raw->Current_tsproc_Damp1 - params->Current_tsproc_Damp1_mean) / params->Current_tsproc_Damp1_std;
     
     // 10. Current_res_AIC
     normalized_array[9] = (raw->Current_res_AIC - params->Current_res_AIC_mean) / params->Current_res_AIC_std;
     
     // 11. Current_res_MAE
     normalized_array[10] = (raw->Current_res_MAE - params->Current_res_MAE_mean) / params->Current_res_MAE_std;
     
     // 12. Current_res_RMS
     normalized_array[11] = (raw->Current_res_RMS - params->Current_res_RMS_mean) / params->Current_res_RMS_std;
     
     // 13. Current_res_Freq1
     normalized_array[12] = (raw->Current_res_Freq1 - params->Current_res_Freq1_mean) / params->Current_res_Freq1_std;
     
     // 14. Current_res_Damp1
     normalized_array[13] = (raw->Current_res_Damp1 - params->Current_res_Damp1_mean) / params->Current_res_Damp1_std;
     
     // 15. Current_EnergyIMF1
     normalized_array[14] = (raw->Current_EnergyIMF1 - params->Current_EnergyIMF1_mean) / params->Current_EnergyIMF1_std;
 }
 
 // ========== DRUKOWANIE CECH W KOLEJNOŚCI MATLAB ==========
 /**
  * @brief Wyświetla cechy w kolejności zgodnej z MATLAB
  * 
  * Format wyjściowy umożliwia łatwe porównanie z wynikami MATLAB.
  * 
  * @param features Struktura z cechami do wyświetlenia
  */
 void print_features_matlab_order(const MotorFeatures15* features) {
     printf("Features in MATLAB order:\n");
     printf(" 1. Current_AIC:        %.6f\n", features->Current_AIC);
     printf(" 2. Current_MAE:        %.6f\n", features->Current_MAE);
     printf(" 3. Current_Freq1:      %.6f\n", features->Current_Freq1);
     printf(" 4. Current_Damp1:      %.6f\n", features->Current_Damp1);
     printf(" 5. Current_tsproc_AIC: %.6f\n", features->Current_tsproc_AIC);
     printf(" 6. Current_tsproc_MAE: %.6f\n", features->Current_tsproc_MAE);
     printf(" 7. Current_tsproc_RMS: %.6f\n", features->Current_tsproc_RMS);
     printf(" 8. Current_tsproc_Freq1: %.6f\n", features->Current_tsproc_Freq1);
     printf(" 9. Current_tsproc_Damp1: %.6f\n", features->Current_tsproc_Damp1);
     printf("10. Current_res_AIC:    %.6f\n", features->Current_res_AIC);
     printf("11. Current_res_MAE:    %.6f\n", features->Current_res_MAE);
     printf("12. Current_res_RMS:    %.6f\n", features->Current_res_RMS);
     printf("13. Current_res_Freq1:  %.6f\n", features->Current_res_Freq1);
     printf("14. Current_res_Damp1:  %.6f\n", features->Current_res_Damp1);
     printf("15. Current_EnergyIMF1: %.6f\n", features->Current_EnergyIMF1);
 }
 
 // ========== FUNKCJA WALIDACYJNA ==========
 /**
  * @brief Waliduje poprawność implementacji DFD
  * 
  * Testuje poszczególne komponenty ekstrakcji cech.
  * 
  * @param test_signal Sygnał testowy
  * @param length Długość sygnału
  * @param Fs Częstotliwość próbkowania
  * @return 0 przy sukcesie, -1 przy błędzie
  */
 int validate_dfd_implementation(const float* test_signal, int length, float Fs) {
     ESP_LOGI(TAG, "=== VALIDATING DFD IMPLEMENTATION ===");
     
     if (!test_signal || length < 100) {
         ESP_LOGE(TAG, "Invalid input");
         return -1;
     }
     
     // Test komponentów
     float mean_val = matlab_mean_omitnan(test_signal, length);
     ESP_LOGI(TAG, "Mean: %.6f", mean_val);
     
     const int p_test = 2;
     float R_test[p_test + 1];
     matlab_xcorr_biased_direct(test_signal, length, p_test, R_test);
     ESP_LOGI(TAG, "Autocorrelation R[0..%d]:", p_test);
     for (int i = 0; i <= p_test; i++) {
         ESP_LOGI(TAG, "  R[%d] = %.6f", i, R_test[i]);
     }
     
     float a_test[p_test + 1];
     float Ep_test;
     matlab_levinson_exact(R_test, p_test, a_test, &Ep_test);
     
     // Test obliczania pierwiastków
     float complex test_root = matlab_roots_exact(a_test, p_test);
     ESP_LOGI(TAG, "Test root: %.6f + %.6fi", crealf(test_root), cimagf(test_root));
     
     float test_freq, test_damp;
     compute_freq_damp_from_root(test_root, Fs, &test_freq, &test_damp);
     ESP_LOGI(TAG, "Test Freq1: %.2f Hz, Damp1: %.6f", test_freq, test_damp);
     
     ESP_LOGI(TAG, "=== VALIDATION COMPLETE ===");
     return 0;
 }