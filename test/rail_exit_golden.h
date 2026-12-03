// Generated from the drone_interceptor commit before the rail-exit change by
//   g++ -std=c++17 -O2 -I/usr/include/eigen3 -DRAIL_EXIT_HEAD_GOLDEN test/controller_rail_exit_test.cpp -o /tmp/rail_exit_head && /tmp/rail_exit_head --record > test/rail_exit_golden.h
// Do not edit by hand.
#pragma once
#include <cstddef>
#include <cstdint>

namespace rail_exit_golden
{
    constexpr int kGoldenRows = 13;
    constexpr int kGoldenValues = 12;
    struct Golden
    {
        const char* name;
        uint64_t hash;
        size_t count;
        int per_row;
        int rows;
        int ticks[kGoldenRows];
        double checkpoint[kGoldenRows][kGoldenValues];
    };

    static const Golden kFormerBoost = {
        "kFormerBoost", 0x93bbc277023bb141ULL, 4000, 10, 13,
        {0, 40, 80, 120, 160, 200, 240, 260, 280, 300, 330, 360, 399},
        {
            {0x1.7b80f2a0c1b3dp+5, 0x0p+0, -0x1.8p+1, 0x0p+0, 0x1.2a1b54dc1b491p+3, 0x1.f4d8381982cf4p+4, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x1.2243499228cc6p+5, -0x1.a92197bd9d9dp-2, -0x1.801d661010395p+0, 0x1.0741d3f114274p-5, 0x1.57e1f944df694p+2, 0x1.e44813188ba05p+4, -0x1.b249d6269b56bp-12, -0x1.d5dd46d90217dp-7, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.1abfb0aa40c3ap+5, -0x1.8e3e1ad5807d6p-1, -0x1.c54afcc18f9d6p-1, -0x1.fd46f7191661cp-5, 0x1.61dd512d4b2fep+2, 0x1.c3e97de6dd895p+4, -0x1.31fa2b9f0684ep-5, -0x1.7938b869f0728p-10, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.1abfb0aa40c3ap+5, -0x1.b76b64207cbaep-1, -0x1.a2e773676e429p-1, 0x1.58b9cb8d6678ap-4, 0x1.9f4df504556d3p+2, 0x1.9eb70ec61a30cp+4, 0x1.2cddaa5550bc7p-5, 0x1.7ab163c51d15p-8, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.1abfb0aa40c3ap+5, -0x1.8620cee31d4cdp-1, -0x1.2dffdc9cb960ap+0, -0x1.8afa5fdb68deap-4, 0x1.88ea3769ec32dp+2, 0x1.78410cb6978acp+4, -0x1.e926feeb58fd6p-5, -0x1.f2c9e4a44ec35p-5, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.1abfb0aa40c3ap+5, -0x1.6e83c405cf101p-1, -0x1.fb3daac8278cdp-2, 0x1.8f96a66634605p-4, 0x1.fd63c75a23302p+1, 0x1.4fa1ddc86b3d3p+4, 0x1.a1c840f3b3ccdp-4, 0x1.22215a366be06p-4, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.1abfb0aa40c3ap+5, -0x1.db65c7a366eaap-2, -0x1.2441280b1d8d7p+0, -0x1.66063c13a03d1p-4, 0x1.1baba003037ap+1, 0x1.32bc5d52ed805p+4, -0x1.c91530a2513e1p-5, -0x1.a7e865532d95cp-5, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.0e3508366ae47p+5, 0x1.b0b0ba43a6413p-2, -0x1.04f42ee47ea6cp+0, -0x1.463a1df6354a6p-5, -0x1.78793302fb98p-3, 0x1.08d14fe63f4d1p+4, -0x1.38c7c4912bccp-4, -0x1.e1cbff17bc884p-6, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.f01a8df94b61dp+4, 0x1.b17cfd3a85e89p-1, -0x1.893add7f8d25bp+0, 0x1.cd01bebcd8a94p-5, -0x1.4abac66362edp+1, 0x1.cdc6dfab59f17p+3, -0x1.8fef882d62ed3p-3, -0x1.094a259ebebd3p-3, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.b8328679835c7p+4, 0x1.e75ce0d67027ep-1, -0x1.b4bc86780413p+0, 0x1.37e25ab1dfc7p-4, -0x1.3ef6fccb4b0fep+2, 0x1.95b65dcc75c21p+3, -0x1.240d8ac6cf592p-3, -0x1.4ef41ee06dbf9p-3, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.774394e03e2e7p+4, 0x1.dd9caf5a2f754p-1, -0x1.e97637321931ap-2, -0x1.69cf05b88d43p-4, -0x1.12aeb198d8bb4p+3, 0x1.8p+3, 0x1.13d73077b3f69p-2, 0x1.27f723aa76576p-4, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.317f8d6d88ecbp+4, 0x1.2b184efb890e8p+0, 0x1.98292eaa2857ap-1, 0x1.78b6a0fcf5f48p-7, -0x1.0f3e46fef4d44p+3, 0x1.8p+3, 0x1.6fa4a3ca2754dp-2, 0x1.54d4bf0952345p-2, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0},
            {0x1.936b690aceb51p+3, 0x1.606c0353eb6d3p+1, -0x1.458c8956f0db3p-1, 0x1.da7e2095b88ap-7, -0x1.0fc8b09c122bap+3, 0x1.8p+3, -0x1.24377576947dp-1, 0x1.28a1a57302706p-5, 0x0p+0, 0x1.889ac5fda42f8p+1, 0x0p+0, 0x0p+0}
        }};
    static const Golden kHeldBoost = {
        "kHeldBoost", 0x07d734de74cea34cULL, 4000, 10, 13,
        {0, 40, 80, 120, 160, 200, 240, 260, 280, 300, 330, 360, 399},
        {
            {0x1.39d013a92a304p+5, 0x0p+0, 0x0p+0, 0x0p+0, 0x1.2a1b54dc1b491p+3, 0x1.f4d8381982cf4p+4, 0x0p+0, 0x1.7e76e791b4be2p-1, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x1.39d013a92a304p+5, 0x0p+0, 0x0p+0, 0x0p+0, 0x1.57e1f944df694p+2, 0x1.e44813188ba05p+4, -0x1.b249d6269b56bp-12, 0x1.7e71f5c78832cp-1, 0x0p+0, 0x1.87b33a3fe29p+1, 0x0p+0, 0x0p+0},
            {0x1.7b80f2a0c1b3dp+5, -0x1.039d8335b9b53p-1, -0x1.b1ce0841f5714p+0, -0x1.7b6fb7211f7d8p-5, 0x1.61dd512d4b2fep+2, 0x1.c3e97de6dd895p+4, -0x1.31fa2b9f0684ep-5, 0x1.a0a38a2027512p-2, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.3c8cede5fdb5dp+5, -0x1.c94b36f9d0db1p-1, -0x1.2b55c2ed8d55dp+1, 0x1.33ea5b160cbdp-4, 0x1.9f4df504556d3p+2, 0x1.9eb70ec61a30cp+4, 0x1.2cddaa5550bc7p-5, 0x1.4721ac762eb8dp-6, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.2852de6768896p+5, -0x1.84bde321b32e5p-1, -0x1.05339ce74a1ccp+1, -0x1.78e2368fb07aep-4, 0x1.88ea3769ec32dp+2, 0x1.78410cb6978acp+4, -0x1.e926feeb58fd6p-5, -0x1.eb6e217dcb581p-5, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.2852de6768896p+5, -0x1.7aeab2971cc1fp-1, -0x1.5caaf11e5687ep+0, 0x1.7d486b40c35e2p-4, 0x1.fd63c75a23302p+1, 0x1.4fa1ddc86b3d3p+4, 0x1.a1c840f3b3ccdp-4, 0x1.225cfb935bf79p-4, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.2852de6768896p+5, -0x1.d5419b1be812ep-2, -0x1.0179941090928p+1, -0x1.559f73ec7b057p-4, 0x1.1baba003037ap+1, 0x1.32bc5d52ed805p+4, -0x1.c91530a2513e1p-5, -0x1.a7e0d86e21d23p-5, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.1b2e10bd00f87p+5, 0x1.9e64517ebb418p-2, -0x1.e471b8e9ac863p+0, -0x1.37483e3409ccep-5, -0x1.78793302fb98p-3, 0x1.08d14fe63f4d1p+4, -0x1.38c7c4912bccp-4, -0x1.e1c8326783255p-6, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.03f601b6b8577p+5, 0x1.9caba2163ece9p-1, -0x1.34c285a155466p+1, 0x1.b7e338be75d06p-5, -0x1.4abac66362edp+1, 0x1.cdc6dfab59f17p+3, -0x1.8fef882d62ed3p-3, -0x1.094a0706fccbep-3, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.cd54db2a3edd7p+4, 0x1.ddb9f09923d64p-1, -0x1.4a010fc6129a8p+1, 0x1.2998b00f3f5dcp-4, -0x1.3ef6fccb4b0fep+2, 0x1.95b65dcc75c21p+3, -0x1.240d8ac6cf592p-3, -0x1.4ef4172dd8752p-3, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.8947d60fe4cbdp+4, 0x1.f164f64258ee6p-1, -0x1.528f24f4b6332p+0, -0x1.593bdbf8d0324p-4, -0x1.12aeb198d8bb4p+3, 0x1.8p+3, 0x1.13d73077b3f69p-2, 0x1.27f7259be3464p-4, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.402a56791d399p+4, 0x1.26c410f444fd2p+0, -0x1.622f6823b1be6p-6, 0x1.6774ab2af22ep-7, -0x1.0f3e46fef4d44p+3, 0x1.8p+3, 0x1.6fa4a3ca2754dp-2, 0x1.54d4bf190437bp-2, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0},
            {0x1.b1f87db2d5623p+3, 0x1.6154b99615229p+1, -0x1.6fb2a8296484ep+0, 0x1.c4c17248e0ep-7, -0x1.0fc8b09c122bap+3, 0x1.8p+3, -0x1.1e2c662e91b5dp-1, 0x1.294611c4ad3d6p-5, 0x0p+0, 0x1.d02e670e17c6ep+1, 0x0p+0, 0x0p+0}
        }};
    static const Golden kLesoStack = {
        "kLesoStack", 0xd544ef036d99c84bULL, 5400, 12, 12,
        {0, 60, 120, 180, 240, 260, 280, 300, 330, 360, 420, 449},
        {
            {0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0, 0x0p+0},
            {0x1p+0, 0x1.e6f3fedbd8c1bp-3, -0x1.86d1736268985p-4, 0x1.3333333333333p-3, 0x1.8d526cc00f28dp+0, 0x1.32b08069c35e6p-1, 0x1.056bf3b35a7a8p-5, -0x1.1a0af6e99c3b9p-7, 0x0p+0, 0x0p+0, 0x1.0bfcc3b073dfdp-5, 0x0p+0},
            {0x1p+0, 0x1.746c510ffe4edp-1, -0x1.4d6625adc985fp-1, 0x1.3333333333333p-3, 0x1.914356e019ee6p+0, 0x1.2f6c1433af5dfp-1, 0x1.91d758eaa4c74p-4, -0x1.e0571b77e2c04p-5, 0x0p+0, 0x0p+0, 0x1.1fd82ca5ede25p-5, 0x0p+0},
            {0x1p+0, 0x1.e3c5b031783f4p+0, -0x1.724adca7a8f42p+0, 0x1.39b789dfe4ecap-2, 0x1.952b5b9ab00d2p+0, 0x1.2d2f1fa24c978p-1, 0x1.ed1d9e4460c1ep-4, -0x1.f740f4c8f076ep-5, 0x1.547920a955969p-2, 0x1.78beea0ecf59fp-4, 0x1.3b84b60c8f442p-5, 0x1.4ab37a8d9075dp-2},
            {0x1p+0, 0x1.2fde4c25aab19p+0, -0x1.94b4475fff2cep+0, 0x1.01186793363f7p-1, 0x1.96c55caace889p+0, 0x1.2a50a4760e941p-1, 0x1.4fe22a1bcce65p-5, -0x1.36f6cf32943bbp-5, 0x1.6c1f3a0bf5975p-2, 0x1.a8396c2d3459p-3, 0x1.63263370389bfp-5, 0x1.644585ae1e25cp-2},
            {0x1p+0, -0x1.a2de4e947645fp+1, -0x1.8ef696c0dfefbp+0, 0x1.395c57a209d14p-1, 0x1.90d5c00224092p+0, 0x1.2862fa8bb8be6p-1, -0x1.73266c783b6e6p-4, -0x1.da0006311187ep-6, 0x1.60809c8f1c184p-2, 0x1.164e85371a9bdp-2, 0x1.828f3b38b521bp-5, 0x1.59f4e6b8eb8e6p-2},
            {0x1p+0, 0x1.a4d50876af839p+0, -0x1.ab8298f10394dp+0, 0x1.6a07079eb5ed1p-1, 0x1.8fb0784ecf2ebp+0, 0x1.211902c04cf39p-1, 0x1.140bc63c7d569p-5, -0x1.8dc311be6133p-6, 0x1.6ba4c2482bbf8p-2, 0x1.4f8fccbab7e9bp-2, 0x1.df7b6a0499444p-5, 0x1.659fb9d8ab5dep-2},
            {0x1p+0, 0x1.20fcbffad08e1p+2, -0x1.a21c067305759p+0, 0x1.7394a0a03d363p-1, 0x1.96654191ac0bap+0, 0x1.1f597b8b496dap-1, 0x1.6c233e3ccdc41p-4, -0x1.6a6353d517ebap-6, 0x1.68e1a6d809724p-2, 0x1.5accf934fcb83p-2, 0x1.04b3027da27dfp-4, 0x1.5eb23ace6e5dbp-2}
        }};
}
