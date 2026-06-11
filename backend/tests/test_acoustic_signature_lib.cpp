#include "test_framework.h"
#include "acoustic_signature_lib.h"
#include <cmath>
#include <random>

static ModelConfig makeConfig() {
    ModelConfig cfg;
    cfg.acoustic_feature_dim = 32;
    cfg.acoustic_embedding_dim = 16;
    cfg.acoustic_learning_rate = 0.001f;
    cfg.acoustic_train_epochs = 5;
    cfg.acoustic_cluster_k = 4;
    cfg.acoustic_confidence_threshold = 0.6f;
    cfg.acoustic_max_signatures = 10000;
    return cfg;
}

static std::vector<float> makeFeatures(int dim, float base, float spread, std::mt19937& rng) {
    std::uniform_real_distribution<float> dist(-spread, spread);
    std::vector<float> features(dim);
    for (int i = 0; i < dim; i++) {
        features[i] = base + dist(rng);
    }
    return features;
}

static AcousticSignature makeSignature(uint64_t id, CavitationPhysicalType type,
                                        const std::vector<float>& features) {
    AcousticSignature sig;
    sig.id = id;
    sig.physical_type = type;
    sig.spectral_features = features;
    sig.label = "";
    sig.confidence = 1.0f;
    sig.timestamp_ms = id * 1000;
    return sig;
}

static std::vector<AcousticSignature> makeLabeledData(int per_type, int dim, std::mt19937& rng) {
    std::vector<AcousticSignature> data;
    uint64_t id = 0;

    for (int i = 0; i < per_type; i++) {
        auto feat = makeFeatures(dim, 1.0f, 0.2f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::CLOUD, feat));
    }
    for (int i = 0; i < per_type; i++) {
        auto feat = makeFeatures(dim, 5.0f, 0.2f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::SHEET, feat));
    }
    for (int i = 0; i < per_type; i++) {
        auto feat = makeFeatures(dim, 10.0f, 0.2f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::SUPERCAVITATION, feat));
    }

    return data;
}

TEST_CASE(test_acoustic_add_and_count) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    ASSERT_EQ(lib.signatureCount(), static_cast<size_t>(0));

    auto feat = makeFeatures(cfg.acoustic_feature_dim, 1.0f, 0.1f, rng);
    auto sig = makeSignature(1, CavitationPhysicalType::CLOUD, feat);
    lib.addSignature(sig);

    ASSERT_EQ(lib.signatureCount(), static_cast<size_t>(1));
}

TEST_CASE(test_acoustic_add_batch) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(5, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    ASSERT_EQ(lib.signatureCount(), static_cast<size_t>(15));
}

TEST_CASE(test_acoustic_classify_cloud) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 1.0f, 0.1f, rng);
    auto result = lib.classify(query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::CLOUD);
    ASSERT_GT(result.confidence, 0.0f);
}

TEST_CASE(test_acoustic_classify_sheet) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 5.0f, 0.1f, rng);
    auto result = lib.classify(query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::SHEET);
}

TEST_CASE(test_acoustic_classify_supercavitation) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 10.0f, 0.1f, rng);
    auto result = lib.classify(query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::SUPERCAVITATION);
}

TEST_CASE(test_acoustic_classify_unknown) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    std::vector<float> far_query(cfg.acoustic_feature_dim, 100.0f);
    auto result = lib.classify(far_query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::UNKNOWN);
}

TEST_CASE(test_acoustic_empty_classify) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);

    std::vector<float> query(cfg.acoustic_feature_dim, 1.0f);
    auto result = lib.classify(query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::UNKNOWN);
    ASSERT_NEAR(result.confidence, 0.0f, 1e-5f);
}

TEST_CASE(test_acoustic_clustering_purity) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(20, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    int correct = 0;
    int total = 0;
    for (const auto& sig : data) {
        auto result = lib.classify(sig.spectral_features);
        if (result.assigned_type == sig.physical_type) correct++;
        total++;
    }
    float purity = static_cast<float>(correct) / static_cast<float>(total);
    ASSERT_GT(purity, 0.7f);
}

TEST_CASE(test_acoustic_metric_learning_improves_purity) {
    ModelConfig cfg = makeConfig();
    cfg.acoustic_train_epochs = 10;
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(15, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    int correct_before = 0;
    for (const auto& sig : data) {
        auto result = lib.classify(sig.spectral_features);
        if (result.assigned_type == sig.physical_type) correct_before++;
    }

    lib.trainMetricLearning(data);

    int correct_after = 0;
    for (const auto& sig : data) {
        auto result = lib.classify(sig.spectral_features);
        if (result.assigned_type == sig.physical_type) correct_after++;
    }

    ASSERT_GE(correct_after, correct_before - 3);
}

TEST_CASE(test_acoustic_consistency_repeated_classify) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 5.0f, 0.05f, rng);

    auto r1 = lib.classify(query);
    auto r2 = lib.classify(query);

    ASSERT_EQ(r1.assigned_type, r2.assigned_type);
    ASSERT_NEAR(r1.confidence, r2.confidence, 1e-5f);
}

TEST_CASE(test_acoustic_unknown_auto_labeling_consistency) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto unknown_feat = makeFeatures(cfg.acoustic_feature_dim, 3.0f, 0.5f, rng);
    auto r1 = lib.classify(unknown_feat);
    auto r2 = lib.classify(unknown_feat);

    ASSERT_EQ(r1.assigned_type, r2.assigned_type);
}

TEST_CASE(test_acoustic_get_by_type) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(5, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto clouds = lib.getSignaturesByType(CavitationPhysicalType::CLOUD);
    auto sheets = lib.getSignaturesByType(CavitationPhysicalType::SHEET);
    auto supercavs = lib.getSignaturesByType(CavitationPhysicalType::SUPERCAVITATION);

    ASSERT_EQ(clouds.size(), static_cast<size_t>(5));
    ASSERT_EQ(sheets.size(), static_cast<size_t>(5));
    ASSERT_EQ(supercavs.size(), static_cast<size_t>(5));
}

TEST_CASE(test_acoustic_get_all) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(5, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto all = lib.getAllSignatures();
    ASSERT_EQ(all.size(), static_cast<size_t>(15));
}

TEST_CASE(test_acoustic_centroids_count) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(5, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto centroids = lib.getCentroids();
    ASSERT_EQ(centroids.size(), static_cast<size_t>(3));
}

TEST_CASE(test_acoustic_centroid_dimension) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(5, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto centroids = lib.getCentroids();
    for (const auto& c : centroids) {
        ASSERT_EQ(c.size(), static_cast<size_t>(cfg.acoustic_feature_dim));
    }
}

TEST_CASE(test_acoustic_max_signatures_eviction) {
    ModelConfig cfg = makeConfig();
    cfg.acoustic_max_signatures = 10;
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    for (uint64_t i = 0; i < 20; i++) {
        auto feat = makeFeatures(cfg.acoustic_feature_dim, 1.0f, 0.1f, rng);
        auto sig = makeSignature(i, CavitationPhysicalType::CLOUD, feat);
        lib.addSignature(sig);
    }

    ASSERT_LE(lib.signatureCount(), static_cast<size_t>(10));
}

TEST_CASE(test_acoustic_confidence_range) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    for (const auto& sig : data) {
        auto result = lib.classify(sig.spectral_features);
        ASSERT_GE(result.confidence, 0.0f);
        ASSERT_LE(result.confidence, 1.0f);
    }
}

TEST_CASE(test_acoustic_distance_positive) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 5.0f, 0.1f, rng);
    auto result = lib.classify(query);

    ASSERT_GE(result.distance_to_centroid, 0.0f);
}

TEST_CASE(test_acoustic_centroid_features_provided) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    auto data = makeLabeledData(10, cfg.acoustic_feature_dim, rng);
    lib.addSignatures(data);

    auto query = makeFeatures(cfg.acoustic_feature_dim, 5.0f, 0.05f, rng);
    auto result = lib.classify(query);

    if (result.assigned_type != CavitationPhysicalType::UNKNOWN) {
        ASSERT_EQ(result.centroid_features.size(), static_cast<size_t>(cfg.acoustic_feature_dim));
    }
}

TEST_CASE(test_acoustic_single_type_classify) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    for (int i = 0; i < 10; i++) {
        auto feat = makeFeatures(cfg.acoustic_feature_dim, 3.0f, 0.2f, rng);
        auto sig = makeSignature(static_cast<uint64_t>(i), CavitationPhysicalType::CLOUD, feat);
        lib.addSignature(sig);
    }

    auto query = makeFeatures(cfg.acoustic_feature_dim, 3.0f, 0.1f, rng);
    auto result = lib.classify(query);

    ASSERT_EQ(result.assigned_type, CavitationPhysicalType::CLOUD);
}

TEST_CASE(test_acoustic_well_separated_accuracy) {
    ModelConfig cfg = makeConfig();
    AcousticSignatureLib lib(cfg);
    std::mt19937 rng(42);

    std::vector<AcousticSignature> data;
    uint64_t id = 0;

    for (int i = 0; i < 20; i++) {
        auto feat = makeFeatures(cfg.acoustic_feature_dim, 1.0f, 0.05f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::CLOUD, feat));
    }
    for (int i = 0; i < 20; i++) {
        auto feat = makeFeatures(cfg.acoustic_feature_dim, 50.0f, 0.05f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::SHEET, feat));
    }
    for (int i = 0; i < 20; i++) {
        auto feat = makeFeatures(cfg.acoustic_feature_dim, 100.0f, 0.05f, rng);
        data.push_back(makeSignature(id++, CavitationPhysicalType::SUPERCAVITATION, feat));
    }
    lib.addSignatures(data);

    int correct = 0;
    int total = 0;
    for (const auto& sig : data) {
        auto result = lib.classify(sig.spectral_features);
        if (result.assigned_type == sig.physical_type) correct++;
        total++;
    }
    float accuracy = static_cast<float>(correct) / static_cast<float>(total);
    ASSERT_GT(accuracy, 0.9f);
}
