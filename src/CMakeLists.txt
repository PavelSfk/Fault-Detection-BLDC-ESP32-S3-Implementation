# CMakeLists.txt - Konfiguracja komponentu głównego systemu diagnostycznego
# Projekt: Diagnostyka uszkodzeń silnika elektrycznego z wykorzystaniem ML
# Autor: Pavel Skabeltsyn
# 
# Plik definiuje kompilację głównego komponentu aplikacji ESP32-S3
# zawierającego system ekstrakcji cech i klasyfikacji drzewem decyzyjnym

# Rejestracja głównego komponentu aplikacji diagnostycznej
# Komponent implementuje pełny pipeline przetwarzania sygnałów
idf_component_register(
    SRCS 
        "main.c"                    # Główny moduł aplikacji z logiką diagnostyczną
        "feature_extractor_15.c"    # Moduł ekstrakcji 15 cech sygnału prądowego
        "tree_model.c"              # Model drzewa decyzyjnego do klasyfikacji stanów
    
    INCLUDE_DIRS "."                # Katalog nagłówków bieżącego komponentu
    
    # Wymagania dotyczące biblioteki DSP do przetwarzania sygnałów
    # ESP-DSP zapewnia zoptymalizowane funkcje dla operacji na sygnałach
    PRIV_REQUIRES esp-dsp
)

# Wymuszenie standardowej nazwy komponentu głównego
# Konwencja ESP-IDF wymaga nazwy 'main' dla głównego komponentu aplikacji
set(COMPONENT_NAME main)