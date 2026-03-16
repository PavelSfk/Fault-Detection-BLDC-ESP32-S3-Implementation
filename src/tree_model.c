/**
 * @file tree_model.c
 * @author Pavel Skabeltsyn
 * @date 2026
 * @brief Implementacja modelu drzewa decyzyjnego Fine Tree
 * 
 * Model wyeksportowany z MATLAB Classification Learner dla
 * klasyfikacji 4 stanów silnika elektrycznego na podstawie
 * 15 cech wyekstrahowanych metodą AR+EMD.
 * 
 * Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
 * 
 * Implementacja własna - autor Pavel Skabeltsyn.
 */

 #include "tree_model.h"
 #include <stdio.h>
 #include <string.h>
 
 // ========== NAZWY KLAS DIAGNOSTYCZNYCH ==========
 
 /**
  * @var class_names[NUM_CLASSES]
  * @brief Tablica tekstowych nazw klas diagnostycznych
  * 
  * Kolejność musi być identyczna jak w MATLAB ClassNames.
  * Używane do czytelnego wyświetlania wyników klasyfikacji.
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 const char* class_names[NUM_CLASSES] = {
     "Elec_Damage",          ///< Uszkodzenia elektryczne
     "Healthy",              ///< Stan zdrowy
     "Mech_Damage",          ///< Uszkodzenia mechaniczne
     "Mech_Elec_Damage"      ///< Uszkodzenia mieszane
 };
 
 // ========== MODEL DRZEWA DECYZYJNEGO FINE TREE ==========
 
 /**
  * @var decision_tree[TREE_SIZE]
  * @brief Drzewo decyzyjne Fine Tree z 13 węzłami
  * 
  * Struktura drzewa odpowiada modelowi wytrenowanemu w MATLAB
  * Classification Learner. Każdy węzeł zawiera:
  * - Indeks testowanej cechy (0-14 dla cech, -1 dla liścia)
  * - Próg podziału (wartość znormalizowana)
  * - Wskaźniki do dzieci (indeksy w tablicy)
  * - Etykietę klasy dla liścia
  * - Prawdopodobieństwo przypisania
  * 
  * UWAGA: Wartości progowe są znormalizowane (Z-score).
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 const TreeNode decision_tree[TREE_SIZE] = {
     // WĘZEŁ 0: test Current_Freq1 <= 0.9860996604
     {
         .feature_index = 2,        // Current_Freq1 (indeks 2 w tablicy cech)
         .threshold = 0.9860996604f,
         .left_child = 1,           // przejdź do węzła 1 jeśli WARUNEK SPEŁNIONY
         .right_child = 2,          // przejdź do węzła 2 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,         // węzeł wewnętrzny (nie liść)
         .probability = 0.0f
     },
     
     // WĘZEŁ 1: test Current_AIC <= -0.0381592214
     {
         .feature_index = 0,        // Current_AIC (indeks 0 w tablicy cech)
         .threshold = -0.0381592214f,
         .left_child = 3,           // przejdź do węzła 3 jeśli WARUNEK SPEŁNIONY
         .right_child = 4,          // przejdź do węzła 4 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,
         .probability = 0.0f
     },
     
     // WĘZEŁ 2: LIŚĆ - Elec_Damage
     {
         .feature_index = -1,       // -1 oznacza liść
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 0,          // Elec_Damage (ID klasy)
         .probability = 1.000000f   // Pewność klasyfikacji
     },
     
     // WĘZEŁ 3: LIŚĆ - Mech_Elec_Damage
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 3,          // Mech_Elec_Damage (poprawione z 0)
         .probability = 1.000000f
     },
     
     // WĘZEŁ 4: test Current_Freq1 <= -0.9596486092
     {
         .feature_index = 2,        // Current_Freq1
         .threshold = -0.9596486092f,
         .left_child = 5,           // przejdź do węzła 5 jeśli WARUNEK SPEŁNIONY
         .right_child = 6,          // przejdź do węzła 6 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,
         .probability = 0.0f
     },
     
     // WĘZEŁ 5: test Current_EnergyIMF1 <= -0.9293131828
     {
         .feature_index = 14,       // Current_EnergyIMF1 (ostatnia cecha)
         .threshold = -0.9293131828f,
         .left_child = 7,           // przejdź do węzła 7 jeśli WARUNEK SPEŁNIONY
         .right_child = 8,          // przejdź do węzła 8 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,
         .probability = 0.0f
     },
     
     // WĘZEŁ 6: test Current_Freq1 <= -0.9450342655
     {
         .feature_index = 2,        // Current_Freq1
         .threshold = -0.9450342655f,
         .left_child = 9,           // przejdź do węzła 9 jeśli WARUNEK SPEŁNIONY
         .right_child = 10,         // przejdź do węzła 10 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,
         .probability = 0.0f
     },
     
     // WĘZEŁ 7: LIŚĆ - Healthy
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 1,          // Healthy (poprawione z 0)
         .probability = 0.971429f   // 34/35 przypadków w zbiorze treningowym
     },
     
     // WĘZEŁ 8: test Current_tsproc_RMS <= 1.0419901609
     {
         .feature_index = 6,        // Current_tsproc_RMS (indeks 6)
         .threshold = 1.0419901609f,
         .left_child = 11,          // przejdź do węzła 11 jeśli WARUNEK SPEŁNIONY
         .right_child = 12,         // przejdź do węzła 12 jeśli WARUNEK NIESPEŁNIONY
         .class_label = -1,
         .probability = 0.0f
     },
     
     // WĘZEŁ 9: LIŚĆ - Mech_Damage
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 2,          // Mech_Damage (poprawione z 0)
         .probability = 0.714286f   // 10/14 przypadków w zbiorze treningowym
     },
     
     // WĘZEŁ 10: LIŚĆ - Mech_Damage
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 2,          // Mech_Damage
         .probability = 1.000000f
     },
     
     // WĘZEŁ 11: LIŚĆ - Mech_Damage
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 2,          // Mech_Damage (poprawione z 0)
         .probability = 0.833333f   // 15/18 przypadków w zbiorze treningowym
     },
     
     // WĘZEŁ 12: LIŚĆ - Healthy
     {
         .feature_index = -1,
         .threshold = 0.0f,
         .left_child = -1,
         .right_child = -1,
         .class_label = 1,          // Healthy (poprawione z 0)
         .probability = 0.888889f   // 16/18 przypadków w zbiorze treningowym
     }
 };
 
 // ========== FUNKCJE POMOCNICZE ==========
 
 /**
  * @brief Konwertuje strukturę cech do tablicy w kolejności MATLAB
  * 
  * Funkcja mapuje pola struktury MotorFeatures15 na tablicę
  * w dokładnej kolejności używanej przez model MATLAB.
  * Kolejność musi być identyczna jak podczas trenowania modelu.
  * 
  * @param features Wskaźnik do struktury z cechami
  * @param array Tablica wyjściowa (15 elementów)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 static void features_to_array(const MotorFeatures15* features, float* array) {
     // Mapowanie zgodne z kolejnością cech w MATLAB
     array[0] = features->Current_AIC;           // MATLAB: Current_AIC
     array[1] = features->Current_MAE;           // MATLAB: Current_MAE
     array[2] = features->Current_Freq1;         // MATLAB: Current_Freq1
     array[3] = features->Current_Damp1;         // MATLAB: Current_Damp1
     array[4] = features->Current_tsproc_AIC;    // MATLAB: Current_tsproc_AIC
     array[5] = features->Current_tsproc_MAE;    // MATLAB: Current_tsproc_MAE
     array[6] = features->Current_tsproc_RMS;    // MATLAB: Current_tsproc_RMS
     array[7] = features->Current_tsproc_Freq1;  // MATLAB: Current_tsproc_Freq1
     array[8] = features->Current_tsproc_Damp1;  // MATLAB: Current_tsproc_Damp1
     array[9] = features->Current_res_AIC;       // MATLAB: Current_res_AIC
     array[10] = features->Current_res_MAE;      // MATLAB: Current_res_MAE
     array[11] = features->Current_res_RMS;      // MATLAB: Current_res_RMS
     array[12] = features->Current_res_Freq1;    // MATLAB: Current_res_Freq1
     array[13] = features->Current_res_Damp1;    // MATLAB: Current_res_Damp1
     array[14] = features->Current_EnergyIMF1;   // MATLAB: Current_EnergyIMF1
 }
 
 // ========== FUNKCJE KLASYFIKACYJNE ==========
 
 /**
  * @brief Klasyfikuje stan silnika na podstawie tablicy cech
  * 
  * Funkcja przetwarza drzewo decyzyjne od korzenia (węzeł 0)
  * do liścia, podejmując decyzje na podstawie znormalizowanych
  * wartości cech. Zawiera tryb debugowania pokazujący ścieżkę
  * decyzyjną.
  * 
  * @param features Tablica 15 znormalizowanych cech (Z-score)
  * @return Przewidziana klasa silnika (MotorClass)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 MotorClass tree_predict_from_array(const float features[NUM_FEATURES]) {
     int node_idx = 0;  // Start od korzenia (węzeł 0)
     
     printf("\n=== ŚCIEŻKA DECYZYJNA DRZEWA ===\n");
     
     while (1) {
         const TreeNode* node = &decision_tree[node_idx];
         
         // Sprawdzenie czy węzeł jest liściem
         if (node->feature_index == -1) {
             printf("LIŚĆ Węzeł %d -> Klasa %s (id=%d, prawdopodobieństwo=%.3f)\n", 
                    node_idx, class_names[node->class_label], 
                    node->class_label, node->probability);
             return (MotorClass)node->class_label;
         }
         
         // Pobranie wartości testowanej cechy
         float value = features[node->feature_index];
         
         // Wyświetlenie informacji debugowej
         printf("Węzeł %d: cecha[%d]=%.6f <= %.6f? ", 
                node_idx, node->feature_index, value, node->threshold);
         
         // Podjęcie decyzji: przejście do lewego lub prawego dziecka
         if (value <= node->threshold) {
             printf("TAK -> przejdź do węzła %d\n", node->left_child);
             node_idx = node->left_child;
         } else {
             printf("NIE -> przejdź do węzła %d\n", node->right_child);
             node_idx = node->right_child;
         }
         
         // Zabezpieczenie przed błędnymi indeksami
         if (node_idx < 0 || node_idx >= TREE_SIZE) {
             printf("BŁĄD: Nieprawidłowy indeks węzła %d!\n", node_idx);
             return ELEC_DAMAGE;  // Zwróć domyślną klasę w przypadku błędu
         }
     }
 }
 
 /**
  * @brief Klasyfikuje stan silnika na podstawie struktury cech
  * 
  * Wrapper funkcji tree_predict_from_array() konwertujący
  * strukturę MotorFeatures15 do tablicy przed klasyfikacją.
  * 
  * @param features Wskaźnik do struktury z cechami diagnostycznymi
  * @return Przewidziana klasa silnika (MotorClass)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 MotorClass tree_predict(const MotorFeatures15* features) {
     float feature_array[NUM_FEATURES];
     features_to_array(features, feature_array);
     return tree_predict_from_array(feature_array);
 }