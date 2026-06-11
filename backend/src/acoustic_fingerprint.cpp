#include "acoustic_fingerprint.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

bool AcousticFingerprint::GPUFeatureExtractor::isGpuAvailable() {
    return false;
}

void AcousticFingerprint::GPUFeatureExtractor::extractFeaturesGPU(const std::vector<float>& input, std::vector<float>& output) {
}

void AcousticFingerprint::GPUFeatureExtractor::extractFeaturesCPU(const std::vector<float>& input, std::vector<float>& output) {
    output = input;
}

AcousticFingerprint::AcousticFingerprint(const ModelConfig& config)
    : config_(config), rng_(std::random_device{}()) {
    initializeMetricMatrix();
}

void AcousticFingerprint::initializeMetricMatrix() {
    int D = config_.acoustic_feature_dim;
    metric_matrix_.assign(D * D, 0.0f);
    for (int i = 0; i < D; i++) {
        metric_matrix_[i * D + i] = 1.0f;
    }
}

std::vector<float> AcousticFingerprint::metricTransform(const std::vector<float>& x) {
    int D = config_.acoustic_feature_dim;
    std::vector<float> y(D, 0.0f);
    for (int i = 0; i < D; i++) {
        for (int j = 0; j < D; j++) {
            y[i] += metric_matrix_[i * D + j] * x[j];
        }
    }
    return y;
}

float AcousticFingerprint::mahalanobisDistance(const std::vector<float>& a,
                                                  const std::vector<float>& b) {
    int D = config_.acoustic_feature_dim;
    std::vector<float> diff(D);
    for (int i = 0; i < D; i++) {
        diff[i] = a[i] - b[i];
    }
    std::vector<float> transformed = metricTransform(diff);
    float dot = 0.0f;
    for (int i = 0; i < D; i++) {
        dot += diff[i] * transformed[i];
    }
    return std::sqrt(std::max(0.0f, dot));
}

float AcousticFingerprint::euclideanDistance(const std::vector<float>& a,
                                                const std::vector<float>& b) {
    float sum = 0.0f;
    for (size_t i = 0; i < a.size(); i++) {
        float d = a[i] - b[i];
        sum += d * d;
    }
    return std::sqrt(sum);
}

std::vector<float> AcousticFingerprint::computeSignatureFeatures(const SpectrumFeature& spectrum) {
    std::vector<float> features;

    for (int i = 0; i < 16; i++) {
        features.push_back(i < static_cast<int>(spectrum.wavelet_energy.size())
            ? spectrum.wavelet_energy[i] : 0.0f);
    }

    float bp_low = static_cast<float>(spectrum.band_power_low);
    float bp_mid = static_cast<float>(spectrum.band_power_mid);
    float bp_high = static_cast<float>(spectrum.band_power_high);
    float dom_freq = spectrum.dominant_freq / 1000.0f;
    float total_pow = static_cast<float>(spectrum.total_power);

    float ratio_hl = (bp_low > 1e-6f) ? bp_high / bp_low : 0.0f;
    float ratio_hm = (bp_mid > 1e-6f) ? bp_high / bp_mid : 0.0f;

    float we_high_mean = 0.0f;
    int we_high_count = 0;
    for (int i = 8; i < static_cast<int>(spectrum.wavelet_energy.size()) && i < 16; i++) {
        we_high_mean += spectrum.wavelet_energy[i];
        we_high_count++;
    }
    we_high_mean = (we_high_count > 0) ? we_high_mean / we_high_count : 0.0f;

    float we_low_mean = 0.0f;
    int we_low_count = 0;
    for (int i = 0; i < static_cast<int>(spectrum.wavelet_energy.size()) && i < 8; i++) {
        we_low_mean += spectrum.wavelet_energy[i];
        we_low_count++;
    }
    we_low_mean = (we_low_count > 0) ? we_low_mean / we_low_count : 0.0f;

    float total_power_f = static_cast<float>(spectrum.total_power);
    float high_freq_ratio = (total_power_f > 1e-6f) ? bp_high / total_power_f : 0.0f;
    float mid_freq_ratio = (total_power_f > 1e-6f) ? bp_mid / total_power_f : 0.0f;
    float low_freq_ratio = (total_power_f > 1e-6f) ? bp_low / total_power_f : 0.0f;

    float spectral_centroid = 0.0f;
    float spectral_spread = 0.0f;
    float spectral_skewness_approx = 0.0f;
    float spectral_kurtosis_approx = 0.0f;

    if (!spectrum.fft_magnitude.empty()) {
        float sum_mag = 0.0f;
        for (float m : spectrum.fft_magnitude) sum_mag += m;

        if (sum_mag > 1e-6f) {
            for (size_t i = 0; i < spectrum.fft_magnitude.size(); i++) {
                spectral_centroid += static_cast<float>(i) * spectrum.fft_magnitude[i];
            }
            spectral_centroid /= sum_mag;

            float spread_sum = 0.0f;
            float skew_sum = 0.0f;
            float kurt_sum = 0.0f;
            for (size_t i = 0; i < spectrum.fft_magnitude.size(); i++) {
                float diff = static_cast<float>(i) - spectral_centroid;
                spread_sum += spectrum.fft_magnitude[i] * diff * diff;
                skew_sum += spectrum.fft_magnitude[i] * diff * diff * diff;
                kurt_sum += spectrum.fft_magnitude[i] * diff * diff * diff * diff;
            }
            spectral_spread = std::sqrt(spread_sum / sum_mag);
            float spread3 = spectral_spread * spectral_spread * spectral_spread;
            float spread4 = spread3 * spectral_spread;
            if (spread3 > 1e-6f) spectral_skewness_approx = skew_sum / (sum_mag * spread3);
            if (spread4 > 1e-6f) spectral_kurtosis_approx = kurt_sum / (sum_mag * spread4);
        }
    }

    features.push_back(bp_low);
    features.push_back(bp_mid);
    features.push_back(bp_high);
    features.push_back(dom_freq);
    features.push_back(total_pow);
    features.push_back(ratio_hl);
    features.push_back(ratio_hm);
    features.push_back(we_high_mean);
    features.push_back(we_low_mean);
    features.push_back(high_freq_ratio);
    features.push_back(mid_freq_ratio);
    features.push_back(low_freq_ratio);
    features.push_back(spectral_centroid);
    features.push_back(spectral_spread);
    features.push_back(spectral_skewness_approx);
    features.push_back(spectral_kurtosis_approx);

    for (auto& v : features) {
        v = std::max(-100.0f, std::min(100.0f, v));
    }

    features.resize(config_.acoustic_feature_dim, 0.0f);

    return features;
}

void AcousticFingerprint::addSignature(const AcousticSignature& sig) {
    std::lock_guard<std::mutex> lock(mutex_);
    signatures_.push_back(sig);
    if (signatures_.size() > config_.acoustic_max_signatures) {
        signatures_.erase(signatures_.begin());
    }
    updateCentroids();
}

void AcousticFingerprint::addSignatures(const std::vector<AcousticSignature>& sigs) {
    std::lock_guard<std::mutex> lock(mutex_);
    signatures_.insert(signatures_.end(), sigs.begin(), sigs.end());
    if (signatures_.size() > config_.acoustic_max_signatures) {
        size_t excess = signatures_.size() - config_.acoustic_max_signatures;
        signatures_.erase(signatures_.begin(), signatures_.begin() + excess);
    }
    updateCentroids();
    if (signatures_.size() >= 10 && !dae_.trained) {
        trainDAE(signatures_);
        updateCentroids();
    }
}

void AcousticFingerprint::updateCentroids() {
    centroids_.clear();

    static const CavitationPhysicalType types[] = {
        CavitationPhysicalType::CLOUD,
        CavitationPhysicalType::SHEET,
        CavitationPhysicalType::SUPERCAVITATION
    };

    int D = config_.acoustic_feature_dim;

    for (CavitationPhysicalType type : types) {
        std::vector<const AcousticSignature*> type_sigs;
        for (const auto& sig : signatures_) {
            if (sig.physical_type == type) {
                type_sigs.push_back(&sig);
            }
        }

        if (type_sigs.empty()) continue;

        Centroid c;
        c.type = type;
        c.features.assign(D, 0.0f);
        c.count = type_sigs.size();

        for (const auto* sig : type_sigs) {
            std::vector<float> feat(sig->spectral_features.begin(),
                                     sig->spectral_features.begin() + std::min(D, static_cast<int>(sig->spectral_features.size())));
            feat.resize(D, 0.0f);
            feat = extractFeatures(feat);
            for (int i = 0; i < D; i++) {
                c.features[i] += feat[i];
            }
        }

        for (int i = 0; i < D; i++) {
            c.features[i] /= static_cast<float>(c.count);
        }

        centroids_.push_back(std::move(c));
    }
}

AcousticClusterResult AcousticFingerprint::classify(const std::vector<float>& spectral_features) {
    std::lock_guard<std::mutex> lock(mutex_);

    AcousticClusterResult result;
    result.assigned_type = CavitationPhysicalType::UNKNOWN;
    result.distance_to_centroid = 0.0f;
    result.confidence = 0.0f;

    if (centroids_.empty()) {
        return result;
    }

    std::vector<float> features = extractFeatures(spectral_features);

    float min_dist = std::numeric_limits<float>::max();
    int best_idx = -1;

    for (size_t i = 0; i < centroids_.size(); i++) {
        float dist = mahalanobisDistance(features, centroids_[i].features);
        if (dist < min_dist) {
            min_dist = dist;
            best_idx = static_cast<int>(i);
        }
    }

    float confidence = 1.0f / (1.0f + min_dist);

    if (confidence < config_.acoustic_confidence_threshold) {
        result.distance_to_centroid = min_dist;
        return result;
    }

    result.assigned_type = centroids_[best_idx].type;
    result.distance_to_centroid = min_dist;
    result.confidence = confidence;
    result.centroid_features = centroids_[best_idx].features;

    return result;
}

void AcousticFingerprint::trainMetricLearning(const std::vector<AcousticSignature>& labeled_data) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (labeled_data.size() < 2) return;

    int D = config_.acoustic_feature_dim;
    if (metric_matrix_.size() != static_cast<size_t>(D * D)) {
        initializeMetricMatrix();
    }

    float lr = config_.acoustic_learning_rate;
    float margin = 1.0f;
    float epsilon = 1e-4f;

    for (int epoch = 0; epoch < config_.acoustic_train_epochs; epoch++) {
        for (size_t a = 0; a < labeled_data.size(); a++) {
            const auto& anchor = labeled_data[a];
            if (anchor.spectral_features.size() != static_cast<size_t>(D)) continue;

            std::vector<float> anchor_feat = extractFeatures(anchor.spectral_features);

            int pos_idx = -1;
            float pos_dist = std::numeric_limits<float>::max();
            int neg_idx = -1;
            float neg_dist = std::numeric_limits<float>::max();

            for (size_t j = 0; j < labeled_data.size(); j++) {
                if (j == a) continue;
                if (labeled_data[j].spectral_features.size() != static_cast<size_t>(D)) continue;

                std::vector<float> j_feat = extractFeatures(labeled_data[j].spectral_features);

                float dist = mahalanobisDistance(anchor_feat, j_feat);

                if (labeled_data[j].physical_type == anchor.physical_type) {
                    if (dist < pos_dist) {
                        pos_dist = dist;
                        pos_idx = static_cast<int>(j);
                    }
                } else {
                    if (dist < neg_dist) {
                        neg_dist = dist;
                        neg_idx = static_cast<int>(j);
                    }
                }
            }

            if (pos_idx < 0 || neg_idx < 0) continue;

            std::vector<float> pos_feat = extractFeatures(labeled_data[pos_idx].spectral_features);
            std::vector<float> neg_feat = extractFeatures(labeled_data[neg_idx].spectral_features);

            float base_loss = tripletLoss(anchor_feat, pos_feat, neg_feat, margin);

            if (base_loss <= 0.0f) continue;

            for (size_t i = 0; i < metric_matrix_.size(); i++) {
                metric_matrix_[i] += epsilon;
                float new_loss = tripletLoss(anchor_feat, pos_feat, neg_feat, margin);
                float grad = (new_loss - base_loss) / epsilon;
                metric_matrix_[i] -= epsilon;
                metric_matrix_[i] -= lr * grad;
            }
        }

        for (int i = 0; i < D; i++) {
            metric_matrix_[i * D + i] = std::max(metric_matrix_[i * D + i], 0.001f);
            for (int j = i + 1; j < D; j++) {
                float avg = (metric_matrix_[i * D + j] + metric_matrix_[j * D + i]) * 0.5f;
                metric_matrix_[i * D + j] = avg;
                metric_matrix_[j * D + i] = avg;
            }
        }
    }

    updateCentroids();
}

float AcousticFingerprint::tripletLoss(const std::vector<float>& anchor,
                                          const std::vector<float>& positive,
                                          const std::vector<float>& negative,
                                          float margin) {
    float d_pos = mahalanobisDistance(anchor, positive);
    float d_neg = mahalanobisDistance(anchor, negative);
    return std::max(0.0f, d_pos - d_neg + margin);
}

std::vector<float> AcousticFingerprint::addNoise(const std::vector<float>& input, float noise_std) {
    std::normal_distribution<float> dist(0.0f, noise_std);
    std::vector<float> noisy(input.size());
    for (size_t i = 0; i < input.size(); i++) {
        noisy[i] = std::max(-100.0f, std::min(100.0f, input[i] + dist(rng_)));
    }
    return noisy;
}

std::vector<float> AcousticFingerprint::daeForward(const std::vector<float>& input) {
    int H = config_.acoustic_dae_hidden_dim;
    int D = config_.acoustic_feature_dim;

    std::vector<float> hidden(H, 0.0f);
    for (int h = 0; h < H; h++) {
        float sum = dae_.encoder_bias[h];
        for (int d = 0; d < D; d++) {
            sum += dae_.encoder_weights[h * D + d] * input[d];
        }
        hidden[h] = std::max(0.0f, std::min(100.0f, sum));
    }

    std::vector<float> output(D, 0.0f);
    for (int d = 0; d < D; d++) {
        float sum = dae_.decoder_bias[d];
        for (int h = 0; h < H; h++) {
            sum += dae_.decoder_weights[d * H + h] * hidden[h];
        }
        output[d] = std::max(-100.0f, std::min(100.0f, sum));
    }

    return output;
}

std::vector<float> AcousticFingerprint::daeEncode(const std::vector<float>& input) {
    int H = config_.acoustic_dae_hidden_dim;
    int D = config_.acoustic_feature_dim;

    std::vector<float> hidden(H, 0.0f);
    for (int h = 0; h < H; h++) {
        float sum = dae_.encoder_bias[h];
        for (int d = 0; d < D; d++) {
            sum += dae_.encoder_weights[h * D + d] * input[d];
        }
        hidden[h] = std::max(0.0f, std::min(100.0f, sum));
    }

    return hidden;
}

void AcousticFingerprint::trainDAE(const std::vector<AcousticSignature>& data) {
    int H = config_.acoustic_dae_hidden_dim;
    int D = config_.acoustic_feature_dim;
    float lr = config_.acoustic_dae_learning_rate;
    float noise_std = config_.acoustic_dae_noise_std;
    int epochs = config_.acoustic_dae_train_epochs;
    float epsilon = 1e-4f;

    if (epochs <= 0) return;

    float encoder_scale = std::sqrt(2.0f / static_cast<float>(D));
    std::normal_distribution<float> enc_init(0.0f, encoder_scale);
    dae_.encoder_weights.assign(H * D, 0.0f);
    for (auto& w : dae_.encoder_weights) w = enc_init(rng_);
    dae_.encoder_bias.assign(H, 0.0f);

    float decoder_scale = std::sqrt(2.0f / static_cast<float>(H));
    std::normal_distribution<float> dec_init(0.0f, decoder_scale);
    dae_.decoder_weights.assign(D * H, 0.0f);
    for (auto& w : dae_.decoder_weights) w = dec_init(rng_);
    dae_.decoder_bias.assign(D, 0.0f);

    for (int epoch = 0; epoch < epochs; epoch++) {
        for (const auto& sig : data) {
            if (static_cast<int>(sig.spectral_features.size()) != D) continue;

            const auto& original = sig.spectral_features;
            auto noisy = addNoise(original, noise_std);
            auto reconstructed = daeForward(noisy);

            float loss = 0.0f;
            for (int d = 0; d < D; d++) {
                float diff = reconstructed[d] - original[d];
                loss += diff * diff;
            }
            loss /= static_cast<float>(D);

            for (auto& w : dae_.encoder_weights) {
                float saved = w;
                w += epsilon;
                auto recon_plus = daeForward(noisy);
                float loss_plus = 0.0f;
                for (int d = 0; d < D; d++) {
                    float diff = recon_plus[d] - original[d];
                    loss_plus += diff * diff;
                }
                loss_plus /= static_cast<float>(D);
                w = saved;
                float grad = (loss_plus - loss) / epsilon;
                grad = std::max(-1.0f, std::min(1.0f, grad));
                w -= lr * grad;
                w = std::max(-5.0f, std::min(5.0f, w));
            }

            for (auto& b : dae_.encoder_bias) {
                float saved = b;
                b += epsilon;
                auto recon_plus = daeForward(noisy);
                float loss_plus = 0.0f;
                for (int d = 0; d < D; d++) {
                    float diff = recon_plus[d] - original[d];
                    loss_plus += diff * diff;
                }
                loss_plus /= static_cast<float>(D);
                b = saved;
                float grad = (loss_plus - loss) / epsilon;
                grad = std::max(-1.0f, std::min(1.0f, grad));
                b -= lr * grad;
                b = std::max(-5.0f, std::min(5.0f, b));
            }

            for (auto& w : dae_.decoder_weights) {
                float saved = w;
                w += epsilon;
                auto recon_plus = daeForward(noisy);
                float loss_plus = 0.0f;
                for (int d = 0; d < D; d++) {
                    float diff = recon_plus[d] - original[d];
                    loss_plus += diff * diff;
                }
                loss_plus /= static_cast<float>(D);
                w = saved;
                float grad = (loss_plus - loss) / epsilon;
                grad = std::max(-1.0f, std::min(1.0f, grad));
                w -= lr * grad;
                w = std::max(-5.0f, std::min(5.0f, w));
            }

            for (auto& b : dae_.decoder_bias) {
                float saved = b;
                b += epsilon;
                auto recon_plus = daeForward(noisy);
                float loss_plus = 0.0f;
                for (int d = 0; d < D; d++) {
                    float diff = recon_plus[d] - original[d];
                    loss_plus += diff * diff;
                }
                loss_plus /= static_cast<float>(D);
                b = saved;
                float grad = (loss_plus - loss) / epsilon;
                grad = std::max(-1.0f, std::min(1.0f, grad));
                b -= lr * grad;
                b = std::max(-5.0f, std::min(5.0f, b));
            }
        }
    }

    dae_.trained = true;
}

std::vector<AcousticSignature> AcousticFingerprint::getSignaturesByType(CavitationPhysicalType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<AcousticSignature> result;
    for (const auto& sig : signatures_) {
        if (sig.physical_type == type) {
            result.push_back(sig);
        }
    }
    return result;
}

std::vector<AcousticSignature> AcousticFingerprint::getAllSignatures() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return signatures_;
}

std::vector<std::vector<float>> AcousticFingerprint::getCentroids() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::vector<float>> result;
    for (const auto& c : centroids_) {
        result.push_back(c.features);
    }
    return result;
}

size_t AcousticFingerprint::signatureCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return signatures_.size();
}

void AcousticFingerprint::setGpuEnabled(bool enabled) {
    gpu_enabled_ = enabled;
}

std::vector<float> AcousticFingerprint::extractFeatures(const std::vector<float>& input) {
    std::vector<float> output;
    if (gpu_enabled_ && gpu_extractor_.isGpuAvailable()) {
        gpu_extractor_.extractFeaturesGPU(input, output);
    } else {
        gpu_extractor_.extractFeaturesCPU(input, output);
    }
    return output;
}
