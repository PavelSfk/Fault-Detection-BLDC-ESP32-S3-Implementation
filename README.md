# Electric Motor Fault Diagnosis System on ESP32-S3 Platform

## Project Description

This project implements a BLDC (Brushless DC) motor fault diagnosis system on the ESP32-S3 microcontroller platform. The system performs the full signal processing pipeline, including data acquisition, feature extraction using the autoregressive method combined with empirical modal decomposition (AR+EMD), and state classification using a decision tree.

The project was developed as a thesis by **Pavel Skabeltsyn**.

## File Structure

### Source Files

#### `feature_extractor_15.c/h`
- Implementation of 15 diagnostic features with exact replication of MATLAB DFD algorithms  
- Translates MATLAB Diagnostic Feature Designer algorithms to C  
- Implemented MATLAB functions: `xcorr()`, `levinson()`, `roots()`, `filter()`, `rms()`, `var()`, `mean()`, EMD EnergyIMF1, `detrend()`

#### `main.c`
- Main decision tree diagnostic module for ESP32-S3  
- Implements confusion matrix  
- Batch test management system  
- Integration of feature extraction and classification  

#### `tree_model.c/h`
- Fine Tree decision tree model exported from MATLAB Classification Learner  
- Contains 13 nodes and classifies 4 motor states  

#### `test_esp32_files_H/`
- Header files with test current signal data  
- Data from experiments 45-49 and 50-55 (50-55 active by default)  
- Each file contains 32,768 signal samples  

### Configuration Files

#### `CMakeLists.txt`
- Main ESP-IDF project configuration file  
- Defines folder and component structure  

#### `partitions.csv`
- ESP32-S3 flash memory partition configuration  
- Defines memory layout for application and filesystem  

#### `platformio.ini`
- Project configuration for PlatformIO  
- Settings for ESP32-S3 XIAO board with 8 MB PSRAM  

## Algorithm Description

### AR+EMD Feature Extraction
The system implements an autoregressive method combined with empirical modal decomposition:

1. **Signal Preprocessing**:
   - Centering: y[n] = x[n] - μ  
   - Linear trend removal via least squares  
   - Residual signal generation  

2. **Autoregressive Modeling**:
   - Compute autocorrelation function with 'biased' normalization  
   - Estimate AR coefficients using Levinson-Durbin method  
   - Determine roots of characteristic polynomial via Durand-Kerner  
   - Compute dominant frequency and damping coefficient  

3. **Empirical Modal Decomposition**:
   - Sifting process with cubic spline interpolation  
   - Identify local extrema  
   - Construct upper and lower envelopes  
   - Extract first modal function (IMF1)  
   - Compute IMF1 energy using Kahan summation  

### Decision Tree Classification
The Fine Tree decision tree model exported from MATLAB Classification Learner includes:

1. **Tree Structure**:
   - 13 decision nodes  
   - 4 diagnostic classes  
   - Tests on normalized features  

2. **Diagnostic Classes**:
   - ELEC_DAMAGE (0) – Electrical faults  
   - HEALTHY (1) – Healthy state  
   - MECH_DAMAGE (2) – Mechanical faults  
   - MECH_ELEC_DAMAGE (3) – Combined mechanical & electrical faults  

## System Testing

### Test Groups
The system supports two test groups:

1. **Group 1:** Experiments 45-49 (commented out by default)  
2. **Group 2:** Experiments 50-55 (active by default)  

### Test Procedure
Each test performs the following steps:

1. Allocate PSRAM memory for the test signal  
2. Extract 15 features using AR+EMD  
3. Normalize features using Z-score  
4. Classify using decision tree  
5. Update the confusion matrix  

### Result Analysis
The system displays:

- 4x4 confusion matrix  
- Accuracy per class  
- Overall system accuracy  

## Technical Parameters

### Hardware Platform
- Microcontroller: ESP32-S3  
- RAM: 512 KB (internal) + 8 MB (PSRAM)  
- Flash memory: 8 MB  
- Clock frequency: 240 MHz  

### Signal Processing Parameters
- Signal length: 32,768 samples  
- Sampling frequency: 50 kHz  
- AR model order: p = 10  
- Number of features: 15  
- Number of classes: 4  

## Results and Validation

### MATLAB Consistency
The implementation achieves high consistency with original MATLAB algorithms:

- AR feature differences: < 0.001%  
- EnergyIMF1 differences: < 0.0002% (due to Kahan summation)  
- Identical classification performance  

### Classification Performance
The system achieves the same classification performance as the MATLAB version:

- Test set accuracy: identical to MATLAB Classification Learner  
- Confusion matrix: identical for both implementations  

### Requirements
- ESP-IDF v5.2 or newer  
- PlatformIO (optional)  
