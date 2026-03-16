/**
 * @file main.c
 * @author Pavel Skabeltsyn
 * @date 2026
 * @brief Główny moduł diagnostyki drzewa decyzyjnego dla ESP32-S3
 * 
 * Ten plik implementuje kompletny system testowania modelu ML
 * do klasyfikacji stanów silnika elektrycznego. System obejmuje:
 * - Implementację macierzy pomyłek (confusion matrix)
 * - System zarządzania testami wsadowymi
 * - Integrację ekstrakcji cech i klasyfikacji
 * - Mechanizmy obsługi pamięci PSRAM ESP32-S3
 * 
 * Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
 * 
 * UWAGA: System testowy jest oryginalną implementacją autora.
 * Wykorzystuje algorytmy ekstrakcji cech z MATLAB DFD i model
 * drzewa decyzyjnego wyeksportowany z MATLAB.
 * 
 * Autor systemu testowego: Pavel Skabeltsyn
 * Źródło algorytmów: MATLAB Diagnostic Feature Designer
 */

 #include <stdio.h>
 #include <string.h>
 #include "freertos/FreeRTOS.h"
 #include "freertos/task.h"
 #include "esp_log.h"
 #include "esp_system.h"
 #include "esp_heap_caps.h"
 #include "driver/uart.h"
 #include "feature_extractor_15.h"
 #include "tree_model.h"
 #include "esp_task_wdt.h"
 
 static const char *TAG = "TREE_MOTOR_DIAG";
 
 // ============================================================================
 // SEKCJA IMPORTU DANYCH TESTOWYCH - MOŻLIWOŚĆ PRZEŁĄCZANIA MIĘDZY GRUPAMI
 // ============================================================================
 
 /* 
  * GRUPA 1: Testy eksperymentów 45-49 - ZAKOMENTOWANA DOMYŚLNIE
  * 
  * Aby aktywować tę grupę testów, należy:
  * 1. Odkomentować poniższe linie importu
  * 2. Odkomentować definicję tablicy tests_group1 w funkcji tree_diagnostics_task()
  * 3. Odkomentować wywołanie run_test_suite() dla grupy 1
  * 4. Zakomentować grupę 2 testów (eksperymenty 50-55)
  */
 /*
 #include "test_esp32_pliki_H/Elec_Damage_exp045.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp046.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp047.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp048.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp049.h"
 #include "test_esp32_pliki_H/Healthy_exp045.h"
 #include "test_esp32_pliki_H/Healthy_exp046.h"
 #include "test_esp32_pliki_H/Healthy_exp047.h"
 #include "test_esp32_pliki_H/Healthy_exp048.h"
 #include "test_esp32_pliki_H/Healthy_exp049.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp045.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp046.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp047.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp048.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp049.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp045.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp046.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp047.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp048.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp049.h"
 */
 
 /* 
  * GRUPA 2: Testy eksperymentów 50-55 - AKTYWNA DOMYŚLNIE
  * 
  * Ta grupa testów jest domyślnie aktywna w bieżącej konfiguracji.
  * Zawiera 24 pliki testowe (6 eksperymentów × 4 klasy diagnostyczne)
  */
 #include "test_esp32_pliki_H/Elec_Damage_exp050.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp051.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp052.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp053.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp054.h"
 #include "test_esp32_pliki_H/Elec_Damage_exp055.h"
 #include "test_esp32_pliki_H/Healthy_exp050.h"
 #include "test_esp32_pliki_H/Healthy_exp051.h"
 #include "test_esp32_pliki_H/Healthy_exp052.h"
 #include "test_esp32_pliki_H/Healthy_exp053.h"
 #include "test_esp32_pliki_H/Healthy_exp054.h"
 #include "test_esp32_pliki_H/Healthy_exp055.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp050.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp051.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp052.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp053.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp054.h"
 #include "test_esp32_pliki_H/Mech_Damage_exp055.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp050.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp051.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp052.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp053.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp054.h"
 #include "test_esp32_pliki_H/Mech_Elec_Damage_exp055.h"
 
 /**
  * @struct TestCase
  * @brief Struktura przechowująca informacje o pojedynczym teście
  * 
  * Zawiera dane sygnału, jego metadane i oczekiwaną klasę.
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 typedef struct {
     const char* name;           ///< Nazwa testu
     const float* current_data;  ///< Wskaźnik do danych sygnału prądowego
     int length;                 ///< Długość sygnału (32768 próbek)
     MotorClass expected_class;  ///< Oczekiwana klasa (ground truth)
 } TestCase;
 
 /**
  * @var confusion_matrix[4][4]
  * @brief Macierz pomyłek 4x4 dla 4 klas diagnostycznych
  * 
  * Indeksy: [rzeczywista_klasa][przewidziana_klasa]
  */
 int confusion_matrix[4][4] = {0};
 
 /**
  * @var class_labels[4]
  * @brief Etykiety klas diagnostycznych
  */
 const char* class_labels[4] = {
     "Elec_Damage", 
     "Healthy", 
     "Mech_Damage", 
     "Mech_Elec_Damage"
 };
 
 /**
  * @brief Wyświetla macierz pomyłek w czytelnym formacie
  * 
  * Funkcja oblicza również dokładność dla każdej klasy osobno.
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 void print_confusion_matrix(void) {
     printf("\n");
     printf("========================================\n");
     printf("     MACIERZ POMYŁEK (4x4)\n");
     printf("========================================\n");
     printf("Rzeczywista \\ Przewidziana ->\n");
     printf("       Elec   Healthy  Mech  Mech+Elec\n");
     printf("       -----  -----  ----- ---------\n");
     
     for (int i = 0; i < 4; i++) {
         const char* short_name;
         switch(i) {
             case 0: short_name = "Elec "; break;
             case 1: short_name = "Heal "; break;
             case 2: short_name = "Mech "; break;
             case 3: short_name = "M+E  "; break;
             default: short_name = "     "; break;
         }
         
         printf("%s |", short_name);
         
         for (int j = 0; j < 4; j++) {
             printf("  %2d  ", confusion_matrix[i][j]);
         }
         printf("\n");
     }
     
     printf("\n");
     printf("WYNIKI WEDŁUG KLAS:\n");
     printf("===================\n");
     
     for (int i = 0; i < 4; i++) {
         int total_actual = 0;
         int correct = confusion_matrix[i][i];
         
         for (int j = 0; j < 4; j++) {
             total_actual += confusion_matrix[i][j];
         }
         
         float accuracy = (total_actual > 0) ? 
                         ((float)correct / total_actual * 100.0f) : 0.0f;
         
         printf("%-20s: %d/%d poprawne (%.1f%%)\n", 
                class_labels[i], correct, total_actual, accuracy);
     }
 }
 
 /**
  * @brief Wykonuje zestaw testów diagnostycznych
  * 
  * Funkcja przetwarza wszystkie testy w tablicy, wykonując:
  * 1. Alokację pamięci PSRAM dla sygnału
  * 2. Ekstrakcję 15 cech metodą AR+EMD
  * 3. Normalizację cech
  * 4. Klasyfikację drzewem decyzyjnym
  * 5. Aktualizację macierzy pomyłek
  * 
  * @param suite_name Nazwa zestawu testów
  * @param tests Tablica testów
  * @param num_tests Liczba testów w tablicy
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 void run_test_suite(const char* suite_name, TestCase* tests, int num_tests) {
     printf("\n========================================\n");
     printf("=== %s ===\n", suite_name);
     printf("========================================\n\n");
     
     int correct_predictions = 0;
     
     for (int i = 0; i < num_tests; i++) {
         printf("[%d/%d] Test: %s\n", i + 1, num_tests, tests[i].name);
         printf("Oczekiwana klasa: %s\n", class_labels[tests[i].expected_class]);
         
         // Alokacja pamięci w PSRAM (wymagane dla dużych sygnałów)
         float* current_psram = (float*)heap_caps_aligned_alloc(
             16, 
             tests[i].length * sizeof(float), 
             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
         );
         
         if (!current_psram) {
             ESP_LOGE(TAG, "Błąd alokacji PSRAM dla %s", tests[i].name);
             continue;
         }
         
         // Kopiowanie danych sygnału do PSRAM
         memcpy(current_psram, tests[i].current_data, 
                tests[i].length * sizeof(float));
         
         // 1. EKSTRAKCJA CECH (AR+EMD)
         MotorFeatures15 raw_features;
         int result = extract_features_dfd_exact(
             current_psram, 
             tests[i].length, 
             &raw_features, 
             50000.0f  // Fs = 50 kHz
         );
         
         // Zwolnienie pamięci PSRAM
         heap_caps_free(current_psram);
         
         if (result != 0) {
             ESP_LOGE(TAG, "Ekstrakcja cech nie powiodła się dla %s", tests[i].name);
             continue;
         }
         
         // 2. NORMALIZACJA CECH (Z-score)
         float normalized_array[15];
         normalize_to_matlab_array(
             &raw_features, 
             normalized_array, 
             &dfd_norm_params
         );
         
         printf("Cechy znormalizowane (3 pierwsze): ");
         for (int j = 0; j < 3; j++) {
             printf("%.3f ", normalized_array[j]);
         }
         printf("...\n");
         
         // 3. KLASYFIKACJA DRZEWEM DECYZYJNYM
         MotorClass predicted = tree_predict_from_array(normalized_array);
         
         printf("Przewidziana klasa: %s\n", class_labels[predicted]);
         
         // Aktualizacja macierzy pomyłek
         confusion_matrix[tests[i].expected_class][predicted]++;
         
         if (predicted == tests[i].expected_class) {
             correct_predictions++;
             printf("✅ POPRAWNE\n");
         } else {
             printf("❌ BŁĘDNE\n");
         }
         
         vTaskDelay(pdMS_TO_TICKS(50)); // Krótka pauza między testami
     }
     
     printf("\n%s Wyniki: %d/%d poprawne (%.1f%%)\n", 
            suite_name, correct_predictions, num_tests,
            ((float)correct_predictions / num_tests) * 100.0f);
 }
 
 /**
  * @brief Główny task diagnostyczny
  * 
  * Koordynuje wykonanie wszystkich testów, zarządza konfiguracją
  * i wyświetla końcowe wyniki. Obsługuje dwie grupy testów:
  * - Grupa 1: Eksperymenty 45-49 (zakomentowana)
  * - Grupa 2: Eksperymenty 50-55 (domyślnie aktywna)
  * 
  * @param pvParameters Parametry taska (nieużywane)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 void tree_diagnostics_task(void *pvParameters) {
     vTaskDelay(pdMS_TO_TICKS(1000));
     
     printf("\n========================================\n");
     printf("=== DIAGNOSTYKA SILNIKA ESP32-S3 ===\n");
     printf("===   Autor: Pavel Skabeltsyn  ===\n");
     printf("========================================\n");
     
     // Inicjalizacja macierzy pomyłek
     memset(confusion_matrix, 0, sizeof(confusion_matrix));
     
     /* 
      * GRUPA 1: Testy eksperymentów 45-49 - ZAKOMENTOWANA
      * 
      * Aby aktywować tę grupę testów, należy:
      * 1. Odkomentować poniższą tablicę tests_group1[]
      * 2. Odkomentować wywołanie run_test_suite() dla grupy 1
      * 3. Zakomentować lub usunąć definicję tests_group2[]
      * 4. Zakomentować wywołanie run_test_suite() dla grupy 2
      */
     /*
     TestCase tests_group1[] = {
         // Uszkodzenia elektryczne 45-49
         {"ELEC_DAMAGE_E45", Elec_Damage_exp045, ELEC_DAMAGE_EXP045_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E46", Elec_Damage_exp046, ELEC_DAMAGE_EXP046_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E47", Elec_Damage_exp047, ELEC_DAMAGE_EXP047_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E48", Elec_Damage_exp048, ELEC_DAMAGE_EXP048_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E49", Elec_Damage_exp049, ELEC_DAMAGE_EXP049_LEN, ELEC_DAMAGE},
         
         // Stan zdrowy 45-49
         {"HEALTHY_E45", Healthy_exp045, HEALTHY_EXP045_LEN, HEALTHY},
         {"HEALTHY_E46", Healthy_exp046, HEALTHY_EXP046_LEN, HEALTHY},
         {"HEALTHY_E47", Healthy_exp047, HEALTHY_EXP047_LEN, HEALTHY},
         {"HEALTHY_E48", Healthy_exp048, HEALTHY_EXP048_LEN, HEALTHY},
         {"HEALTHY_E49", Healthy_exp049, HEALTHY_EXP049_LEN, HEALTHY},
         
         // Uszkodzenia mechaniczne 45-49
         {"MECH_DMG_E45", Mech_Damage_exp045, MECH_DAMAGE_EXP045_LEN, MECH_DAMAGE},
         {"MECH_DMG_E46", Mech_Damage_exp046, MECH_DAMAGE_EXP046_LEN, MECH_DAMAGE},
         {"MECH_DMG_E47", Mech_Damage_exp047, MECH_DAMAGE_EXP047_LEN, MECH_DAMAGE},
         {"MECH_DMG_E48", Mech_Damage_exp048, MECH_DAMAGE_EXP048_LEN, MECH_DAMAGE},
         {"MECH_DMG_E49", Mech_Damage_exp049, MECH_DAMAGE_EXP049_LEN, MECH_DAMAGE},
         
         // Uszkodzenia mieszane 45-49
         {"MECH_ELEC_E45", Mech_Elec_Damage_exp045, MECH_ELEC_DAMAGE_EXP045_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E46", Mech_Elec_Damage_exp046, MECH_ELEC_DAMAGE_EXP046_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E47", Mech_Elec_Damage_exp047, MECH_ELEC_DAMAGE_EXP047_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E48", Mech_Elec_Damage_exp048, MECH_ELEC_DAMAGE_EXP048_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E49", Mech_Elec_Damage_exp049, MECH_ELEC_DAMAGE_EXP049_LEN, MECH_ELEC_DAMAGE},
     };
     
     int num_tests_group1 = sizeof(tests_group1) / sizeof(TestCase);
     run_test_suite("TESTY 45-49", tests_group1, num_tests_group1);
     print_confusion_matrix();
     */
     
     printf("\n========================================\n");
     printf("=== ROZPOCZĘCIE TESTÓW 50-55 ===\n");
     printf("========================================\n");
     
     /* 
      * GRUPA 2: Testy eksperymentów 50-55 - AKTYWNA DOMYŚLNIE
      * 
      * Ta grupa testów zawiera 24 przypadki testowe
      * (6 eksperymentów × 4 klasy diagnostyczne)
      */
     TestCase tests_group2[] = {
         // Uszkodzenia elektryczne 50-55
         {"ELEC_DAMAGE_E50", Elec_Damage_exp050, ELEC_DAMAGE_EXP050_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E51", Elec_Damage_exp051, ELEC_DAMAGE_EXP051_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E52", Elec_Damage_exp052, ELEC_DAMAGE_EXP052_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E53", Elec_Damage_exp053, ELEC_DAMAGE_EXP053_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E54", Elec_Damage_exp054, ELEC_DAMAGE_EXP054_LEN, ELEC_DAMAGE},
         {"ELEC_DAMAGE_E55", Elec_Damage_exp055, ELEC_DAMAGE_EXP055_LEN, ELEC_DAMAGE},
         
         // Stan zdrowy 50-55
         {"HEALTHY_E50", Healthy_exp050, HEALTHY_EXP050_LEN, HEALTHY},
         {"HEALTHY_E51", Healthy_exp051, HEALTHY_EXP051_LEN, HEALTHY},
         {"HEALTHY_E52", Healthy_exp052, HEALTHY_EXP052_LEN, HEALTHY},
         {"HEALTHY_E53", Healthy_exp053, HEALTHY_EXP053_LEN, HEALTHY},
         {"HEALTHY_E54", Healthy_exp054, HEALTHY_EXP054_LEN, HEALTHY},
         {"HEALTHY_E55", Healthy_exp055, HEALTHY_EXP055_LEN, HEALTHY},
         
         // Uszkodzenia mechaniczne 50-55
         {"MECH_DMG_E50", Mech_Damage_exp050, MECH_DAMAGE_EXP050_LEN, MECH_DAMAGE},
         {"MECH_DMG_E51", Mech_Damage_exp051, MECH_DAMAGE_EXP051_LEN, MECH_DAMAGE},
         {"MECH_DMG_E52", Mech_Damage_exp052, MECH_DAMAGE_EXP052_LEN, MECH_DAMAGE},
         {"MECH_DMG_E53", Mech_Damage_exp053, MECH_DAMAGE_EXP053_LEN, MECH_DAMAGE},
         {"MECH_DMG_E54", Mech_Damage_exp054, MECH_DAMAGE_EXP054_LEN, MECH_DAMAGE},
         {"MECH_DMG_E55", Mech_Damage_exp055, MECH_DAMAGE_EXP055_LEN, MECH_DAMAGE},
         
         // Uszkodzenia mieszane 50-55
         {"MECH_ELEC_E50", Mech_Elec_Damage_exp050, MECH_ELEC_DAMAGE_EXP050_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E51", Mech_Elec_Damage_exp051, MECH_ELEC_DAMAGE_EXP051_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E52", Mech_Elec_Damage_exp052, MECH_ELEC_DAMAGE_EXP052_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E53", Mech_Elec_Damage_exp053, MECH_ELEC_DAMAGE_EXP053_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E54", Mech_Elec_Damage_exp054, MECH_ELEC_DAMAGE_EXP054_LEN, MECH_ELEC_DAMAGE},
         {"MECH_ELEC_E55", Mech_Elec_Damage_exp055, MECH_ELEC_DAMAGE_EXP055_LEN, MECH_ELEC_DAMAGE},
     };
     
     int num_tests_group2 = sizeof(tests_group2) / sizeof(TestCase);
     run_test_suite("TESTY 50-55", tests_group2, num_tests_group2);
     
     // Wyświetlenie ostatecznej macierzy pomyłek
     print_confusion_matrix();
     
     // Obliczenie całkowitej dokładności
     int total_correct = 0;
     int total_tests = 0;
     
     for (int i = 0; i < 4; i++) {
         total_correct += confusion_matrix[i][i];
         for (int j = 0; j < 4; j++) {
             total_tests += confusion_matrix[i][j];
         }
     }
     
     printf("\n========================================\n");
     printf("CAŁKOWITA DOKŁADNOŚĆ: %d/%d (%.1f%%)\n",
            total_correct, total_tests,
            ((float)total_correct / total_tests) * 100.0f);
     printf("========================================\n");
     
     // Nieskończona pętla zachowawcza
     while(1) { 
         vTaskDelay(pdMS_TO_TICKS(10000)); 
     }
 }
 
 /**
  * @brief Funkcja główna aplikacji ESP32
  * 
  * Inicjalizuje system, konfiguruje UART, watchdog
  * i uruchamia task diagnostyczny.
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 void app_main(void) {
     // Konfiguracja watchdoga (30 sekund timeout)
     esp_task_wdt_config_t wdt_config = {
         .timeout_ms = 30000,
         .idle_core_mask = 0,
         .trigger_panic = false
     };
     esp_task_wdt_reconfigure(&wdt_config);
     
     // Konfiguracja UART dla komunikacji szeregowej
     uart_config_t uart_config = {
         .baud_rate = 115200,
         .data_bits = UART_DATA_8_BITS,
         .parity = UART_PARITY_DISABLE,
         .stop_bits = UART_STOP_BITS_1,
         .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
     };
     uart_param_config(UART_NUM_0, &uart_config);
     uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
     
     vTaskDelay(pdMS_TO_TICKS(1000));
     
     // Utworzenie i uruchomienie taska diagnostycznego na rdzeniu 1
     xTaskCreatePinnedToCore(
         tree_diagnostics_task,  // Funkcja taska
         "tree_diag",            // Nazwa taska
         65536,                  // Rozmiar stosu
         NULL,                   // Parametry
         5,                      // Priorytet
         NULL,                   // Handle taska
         1                       // Rdzeń (1 dla drugiego rdzenia)
     );
 }