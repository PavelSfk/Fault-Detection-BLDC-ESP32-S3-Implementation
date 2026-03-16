# CMakeLists.txt - Główny plik konfiguracyjny projektu ESP32-S3
# Projekt: Test_matlab_manual_features
# Autor: Pavel Skabeltsyn
# Praca dyplomowa: "Zastosowanie wybranych metod uczenia maszynowego do wykrywania uszkodzeń napędu elektrycznego drona"
# Data: 2026
# 
# Plik definiuje konfigurację projektu ESP-IDF dla systemu
# testowania manualnych cech sygnałowych wygenerowanych w MATLAB

# Minimalna wymagana wersja CMake dla kompatybilności z ESP-IDF 5.2+
cmake_minimum_required(VERSION 3.16.0)

# Konfiguracja struktury katalogów projektu diagnostycznego
# Dodanie niestandardowych katalogów do ścieżek poszukiwań komponentów
set(EXTRA_COMPONENT_DIRS 
    "src"           # Główne źródła systemu diagnostycznego
    "components"    # Dodatkowe komponenty i biblioteki
)

# Inkludacja głównego skryptu konfiguracyjnego ESP-IDF
# Zapewnia integrację z frameworkiem ESP32 i narzędziami kompilacji
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Definicja projektu diagnostyki silnika elektrycznego
# Nazwa projektu odzwierciedla cel testowania cech MATLAB
project(Test_matlab_manual_features)