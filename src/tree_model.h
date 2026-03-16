/**
 * @file tree_model.h
 * @author Pavel Skabeltsyn
 * @date 2026
 * @brief Nagłówek modelu drzewa decyzyjnego dla diagnostyki silnika
 * 
 * Definicje modelu drzewa decyzyjnego Fine Tree wyeksportowanego
 * z MATLAB Classification Learner. Model składa się z 13 węzłów
 * i klasyfikuje 4 stany silnika na podstawie 15 cech.
 * 
 * Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
 * 
 * Implementacja własna - autor Pavel Skabeltsyn.
 */

 #ifndef TREE_MODEL_H
 #define TREE_MODEL_H
 
 #include <stddef.h>
 #include "feature_extractor_15.h"
 
 // ========== PARAMETRY MODELU (MUSZĄ PASOWAĆ DO MATLAB) ==========
 
 /**
  * @def NUM_CLASSES
  * @brief Liczba klas diagnostycznych
  * 
  * Model rozróżnia 4 stany silnika.
  */
 #define NUM_CLASSES 4
 
 /**
  * @def NUM_FEATURES
  * @brief Liczba cech wejściowych
  * 
  * Model wykorzystuje 15 cech wyekstrahowanych metodą AR+EMD.
  */
 #define NUM_FEATURES 15
 
 /**
  * @def TREE_SIZE
  * @brief Liczba węzłów w drzewie decyzyjnym
  * 
  * Drzewo Fine Tree składa się z 13 węzłów (w tym liści).
  */
 #define TREE_SIZE 13
 
 // ========== KLASY DIAGNOSTYCZNE SILNIKA ==========
 
 /**
  * @enum MotorClass
  * @brief Enumeracja klas diagnostycznych silnika
  * 
  * Kody klas muszą być identyczne jak w MATLAB ClassNames.
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 typedef enum {
     ELEC_DAMAGE = 0,           ///< Uszkodzenia elektryczne
     HEALTHY = 1,               ///< Stan zdrowy (prawidłowy)
     MECH_DAMAGE = 2,           ///< Uszkodzenia mechaniczne
     MECH_ELEC_DAMAGE = 3       ///< Uszkodzenia mieszane (mechaniczne + elektryczne)
 } MotorClass;
 
 // ========== STRUKTURA WĘZŁA DRZEWA DECYZYJNEGO ==========
 
 /**
  * @struct TreeNode
  * @brief Struktura reprezentująca węzeł drzewa decyzyjnego
  * 
  * Zawiera wszystkie informacje potrzebne do przetwarzania
  * drzewa binarnego. Struktura jest zoptymalizowana pod kątem
  * wydajności na ESP32.
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 typedef struct {
     int feature_index;     ///< Indeks cechy do testu (-1 dla liścia)
     float threshold;       ///< Próg podziału dla testowanej cechy
     int left_child;        ///< Indeks lewego dziecka (-1 jeśli brak)
     int right_child;       ///< Indeks prawego dziecka (-1 jeśli brak)
     int class_label;       ///< Etykieta klasy dla liścia (-1 dla węzłów)
     float probability;     ///< Prawdopodobieństwo przypisania do klasy
 } TreeNode;
 
 // ========== ZEWNĘTRZNE DEKLARACJE MODELU ==========
 
 /**
  * @var decision_tree[TREE_SIZE]
  * @brief Tablica zawierająca strukturę drzewa decyzyjnego
  * 
  * Model wyeksportowany z MATLAB Classification Learner.
  * Drzewo jest przechowywane w postaci tablicy dla efektywnego
  * dostępu na mikrokontrolerze.
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 extern const TreeNode decision_tree[TREE_SIZE];
 
 /**
  * @var class_names[NUM_CLASSES]
  * @brief Tablica nazw klas diagnostycznych
  * 
  * Nazwy odpowiadające kodom z enumeracji MotorClass.
  * Używane do czytelnego wyświetlania wyników.
  */
 extern const char* class_names[NUM_CLASSES];
 
 // ========== FUNKCJE KLASYFIKACYJNE ==========
 
 /**
  * @brief Klasyfikuje stan silnika na podstawie cech
  * 
  * Funkcja przetwarza drzewo decyzyjne od korzenia do liścia,
  * dokonując klasyfikacji na podstawie 15 cech.
  * 
  * @param features Wskaźnik do struktury z cechami diagnostycznymi
  * @return Przewidziana klasa silnika (MotorClass)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 MotorClass tree_predict(const MotorFeatures15* features);
 
 /**
  * @brief Klasyfikuje stan silnika na podstawie tablicy cech
  * 
  * Alternatywna funkcja klasyfikacji przyjmująca znormalizowane
  * cechy w postaci tablicy. Używana po normalizacji Z-score.
  * 
  * @param features Tablica 15 znormalizowanych cech
  * @return Przewidziana klasa silnika (MotorClass)
  * 
  * Implementacja własna - autor Pavel Skabeltsyn.
  */
 MotorClass tree_predict_from_array(const float features[NUM_FEATURES]);
 
 #endif // TREE_MODEL_H