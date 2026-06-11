#pragma once

#include "common.h"
#include <vector>
#include <mutex>
#include <unordered_map>
#include <random>

class AcousticSignatureLib {
public:
    explicit AcousticSignatureLib(const ModelConfig& config);

    void addSignature(const AcousticSignature& sig);
    void addSignatures(const std::vector<AcousticSignature>& sigs);
    AcousticClusterResult classify(const std::vector<float>& spectral_features);
    void trainMetricLearning(const std::vector<AcousticSignature>& labeled_data);
    std::vector<AcousticSignature> getSignaturesByType(CavitationPhysicalType type) const;
    std::vector<AcousticSignature> getAllSignatures() const;
    std::vector<std::vector<float>> getCentroids() const;
    size_t signatureCount() const;

private:
    struct Centroid {
        CavitationPhysicalType type;
        std::vector<float> features;
        size_t count;
    };

    struct DenoisingAutoencoder {
        std::vector<float> encoder_weights;
        std::vector<float> encoder_bias;
        std::vector<float> decoder_weights;
        std::vector<float> decoder_bias;
        bool trained = false;
    };

    ModelConfig config_;
    mutable std::mutex mutex_;
    std::vector<AcousticSignature> signatures_;
    std::vector<Centroid> centroids_;
    std::vector<float> metric_matrix_;
    std::mt19937 rng_;
    DenoisingAutoencoder dae_;

    float mahalanobisDistance(const std::vector<float>& a, const std::vector<float>& b);
    float euclideanDistance(const std::vector<float>& a, const std::vector<float>& b);
    void updateCentroids();
    std::vector<float> computeSignatureFeatures(const SpectrumFeature& spectrum);
    void initializeMetricMatrix();
    std::vector<float> metricTransform(const std::vector<float>& x);
    float tripletLoss(const std::vector<float>& anchor, const std::vector<float>& positive,
                      const std::vector<float>& negative, float margin);
    std::vector<float> daeForward(const std::vector<float>& input);
    std::vector<float> daeEncode(const std::vector<float>& input);
    void trainDAE(const std::vector<AcousticSignature>& data);
    std::vector<float> addNoise(const std::vector<float>& input, float noise_std);
};
