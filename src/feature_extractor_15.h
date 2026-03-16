/**
 * @file feature_extractor_15.h
 * @author Pavel Skabeltsyn
 * @date 2026
 * @brief Nagłówek ekstraktora 15 cech diagnostycznych AR+EMD
 * 
 * Definicje struktur i funkcji dla ekstrakcji cech metodą 
 * autoregresji z empiryczną dekompozycją modalną.
 * 
 * Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
 * 
 * UWAGA: Struktury danych i interfejsy opracowane na potrzeby implementacji.
 * Algorytmy ekstrakcji cech są wierną replikacją MATLAB Diagnostic Feature Designer.
 * 
 * Projekt struktury danych i interfejsu: Pavel Skabeltsyn
 * Oryginalne algorytmy ekstrakcji: MATLAB DFD (MathWorks)
 */

 #ifndef FEATURE_EXTRACTOR_15_H
 #define FEATURE_EXTRACTOR_15_H
 
 #ifdef __cplusplus
 extern "C" {
 #endif
 
 #include <stdint.h>
 
 // ========== STRUKTURA CECH DIAGNOSTYCZNYCH ==========
 
 /**
  * @struct MotorFeatures15
  * @brief Struktura przechowująca 15 cech diagnostycznych
  * 
  * Cechy wyodrębnione z trzech wariantów sygnału zgodnie z 
  * MATLAB Diagnostic Feature Designer:
  * 1. RAW - sygnał surowy
  * 2. TSPROC - po usunięciu trendu liniowego
  * 3. RES - sygnał rezydualny
  * 4. EMD - energia pierwszej funkcji modalnej
  * 
  * Struktura opracowana na potrzeby implementacji ESP32.
  * Kolejność i nazwy cech identyczne jak w MATLAB.
  * 
  * Projekt struktury: Pavel Skabeltsyn
  * Źródło cech: MATLAB Diagnostic Feature Designer
  */
 typedef struct {
     // Cechy z sygnału surowego (RAW)
     float Current_AIC;          ///< Kryterium Akaike dla modelu AR
     float Current_MAE;          ///< Średni błąd bezwzględny
     float Current_Freq1;        ///< Częstotliwość dominująca [Hz]
     float Current_Damp1;        ///< Współczynnik tłumienia
     
     // Cechy z sygnału po detrendingu (TSPROC)
     float Current_tsproc_AIC;   ///< AIC dla sygnału TSPROC
     float Current_tsproc_MAE;   ///< MAE dla sygnału TSPROC
     float Current_tsproc_RMS;   ///< RMS dla sygnału TSPROC
     float Current_tsproc_Freq1; ///< Częstotliwość dominująca TSPROC
     float Current_tsproc_Damp1; ///< Tłumienie dla TSPROC
     
     // Cechy z sygnału rezydualnego (RES)
     float Current_res_AIC;      ///< AIC dla sygnału RES
     float Current_res_MAE;      ///< MAE dla sygnału RES
     float Current_res_RMS;      ///< RMS dla sygnału RES
     float Current_res_Freq1;    ///< Częstotliwość dominująca RES
     float Current_res_Damp1;    ///< Tłumienie dla RES
     
     // Cecha z empirycznej dekompozycji modalnej
     float Current_EnergyIMF1;   ///< Energia pierwszej funkcji modalnej
 } MotorFeatures15;
 
 // ========== STRUKTURA PARAMETRÓW NORMALIZACJI ==========
 
 /**
  * @struct DFD_NormalizationParams
  * @brief Parametry normalizacji Z-score dla 15 cech
  * 
  * Zawiera średnie i odchylenia standardowe obliczone
  * na zbiorze treningowym w środowisku MATLAB.
  * Używane do skalowania cech zgodnie z procedurą
  * MATLAB Diagnostic Feature Designer.
  * 
  * Struktura opracowana na potrzeby implementacji ESP32.
  * 
  * Projekt struktury: Pavel Skabeltsyn
  * Wartości parametrów: wyeksportowane z MATLAB
  */
 typedef struct {
     // Parametry dla cech RAW
     float Current_AIC_mean;        float Current_AIC_std;
     float Current_MAE_mean;        float Current_MAE_std;
     float Current_Freq1_mean;      float Current_Freq1_std;
     float Current_Damp1_mean;      float Current_Damp1_std;
     
     // Parametry dla cech TSPROC
     float Current_tsproc_AIC_mean; float Current_tsproc_AIC_std;
     float Current_tsproc_MAE_mean; float Current_tsproc_MAE_std;
     float Current_tsproc_RMS_mean; float Current_tsproc_RMS_std;
     float Current_tsproc_Freq1_mean; float Current_tsproc_Freq1_std;
     float Current_tsproc_Damp1_mean; float Current_tsproc_Damp1_std;
     
     // Parametry dla cech RES
     float Current_res_AIC_mean;    float Current_res_AIC_std;
     float Current_res_MAE_mean;    float Current_res_MAE_std;
     float Current_res_RMS_mean;    float Current_res_RMS_std;
     float Current_res_Freq1_mean;  float Current_res_Freq1_std;
     float Current_res_Damp1_mean;  float Current_res_Damp1_std;
     
     // Parametry dla cechy EMD
     float Current_EnergyIMF1_mean; float Current_EnergyIMF1_std;
 } DFD_NormalizationParams;
 
 // ========== STAŁE PARAMETRY NORMALIZACJI ==========
 
 /**
  * @var dfd_norm_params
  * @brief Globalne parametry normalizacji wyeksportowane z MATLAB
  * 
  * Wartości obliczone na zbiorze treningowym zawierającym
  * 240 próbek (60 z każdej klasy). Zapewniają spójność
  * skalowania między środowiskiem MATLAB a ESP32.
  * 
  * Źródło wartości: MATLAB R2023b Diagnostic Feature Designer
  * Liczba próbek treningowych: 240 (60 na klasę)
  * 
  * Implementacja w C: Pavel Skabeltsyn
  * Źródło danych: wyeksportowane z MATLAB
  */
 static const DFD_NormalizationParams dfd_norm_params = {
     // Cechy RAW
     .Current_AIC_mean = -3.918217f,    .Current_AIC_std = 0.474816f,
     .Current_MAE_mean = 0.114627f,     .Current_MAE_std = 0.030071f,
     .Current_Freq1_mean = 6668.756836f, .Current_Freq1_std = 176.844925f,
     .Current_Damp1_mean = 0.007454f,   .Current_Damp1_std = 0.004295f,
     
     // Cechy TSPROC
     .Current_tsproc_AIC_mean = -3.918290f, .Current_tsproc_AIC_std = 0.474750f,
     .Current_tsproc_MAE_mean = 0.114619f,  .Current_tsproc_MAE_std = 0.030065f,
     .Current_tsproc_RMS_mean = 0.144709f,  .Current_tsproc_RMS_std = 0.033902f,
     .Current_tsproc_Freq1_mean = 6668.741699f, .Current_tsproc_Freq1_std = 176.857330f,
     .Current_tsproc_Damp1_mean = 0.007452f, .Current_tsproc_Damp1_std = 0.004293f,
     
     // Cechy RES
     .Current_res_AIC_mean = -3.918185f, .Current_res_AIC_std = 0.474780f,
     .Current_res_MAE_mean = 0.114627f,  .Current_res_MAE_std = 0.030071f,
     .Current_res_RMS_mean = 0.144722f,  .Current_res_RMS_std = 0.033905f,
     .Current_res_Freq1_mean = 6668.756836f, .Current_res_Freq1_std = 176.845154f,
     .Current_res_Damp1_mean = 0.007455f, .Current_res_Damp1_std = 0.004295f,
     
     // Cecha EMD
     .Current_EnergyIMF1_mean = 144.337265f, .Current_EnergyIMF1_std = 410.135864f
 };
 
 // ========== DEKLARACJE FUNKCJI PUBLICZNYCH ==========
 
 /**
  * @brief Ekstrahuje 15 cech diagnostycznych z sygnału prądowego
  * 
  * Implementuje pełny pipeline przetwarzania MATLAB Diagnostic Feature Designer:
  * 1. Przetwarzanie wstępne (centrowanie, detrending)
  * 2. Modelowanie AR metodą Levinsona-Durbina
  * 3. Analiza pierwiastków metodą Duranda-Kernera
  * 4. Empiryczna dekompozycja modalna z interpolacją cubic spline
  * 
  * UWAGA: Algorytm jest wierną translacją MATLAB Diagnostic Feature Designer.
  * 
  * @param current_signal Sygnał prądowy (32768 próbek)
  * @param length Długość sygnału (musi być 32768)
  * @param features Wskaźnik do struktury wynikowej
  * @param Fs Częstotliwość próbkowania [Hz] (domyślnie 50000)
  * 
  * @return 0 przy sukcesie, kod błędu w przeciwnym razie
  * 
  * Implementacja w języku C: Pavel Skabeltsyn
  * Oryginalny algorytm: MATLAB Diagnostic Feature Designer (MathWorks)
  */
 int extract_features_dfd_exact(const float* current_signal, int length,
                                MotorFeatures15* features, float Fs);
 
 /**
  * @brief Normalizuje cechy metodą Z-score
  * 
  * Stosuje transformację: x_norm = (x - μ) / σ
  * gdzie μ i σ to parametry ze zbioru treningowego.
  * Kolejność cech musi być identyczna jak w MATLAB.
  * 
  * @param raw Wskaźnik do surowych cech
  * @param normalized_array Tablica wyjściowa (15 elementów)
  * @param params Parametry normalizacji (średnie i odchylenia)
  * 
  * Implementacja w języku C: Pavel Skabeltsyn
  * Metoda normalizacji: standardowa transformacja Z-score
  */
 void normalize_to_matlab_array(const MotorFeatures15* raw,
                                float normalized_array[15],
                                const DFD_NormalizationParams* params);
 
 /**
  * @brief Wyświetla cechy w kolejności zgodnej z MATLAB
  * 
  * Format wyjściowy umożliwia łatwe porównanie z wynikami
  * uzyskanymi w środowisku MATLAB. Używane do debugowania
  * i weryfikacji zgodności implementacji.
  * 
  * @param features Wskaźnik do struktury z cechami
  * 
  * Implementacja w języku C: Pavel Skabeltsyn
  * Kolejność wyświetlania: identyczna jak w MATLAB DFD
  */
 void print_features_matlab_order(const MotorFeatures15* features);
 
 #ifdef __cplusplus
 }
 #endif
 
 #endif // FEATURE_EXTRACTOR_15_H