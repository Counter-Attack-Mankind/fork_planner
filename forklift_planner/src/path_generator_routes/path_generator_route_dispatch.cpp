#include "forklift_planner/path_generator.h"

RoughPath PathGenerator::generate(const Slot& src, const Slot& tgt,
                                  PathGenerationInfo* info) const {
    switch (route_mode_) {
        case PathGeneratorRouteMode::A1_TO_B:
            if (src.id == 101 && tgt.id >= 0 && tgt.row_id >= 0 && tgt.row_id < 8)
                return generateA1LaneRoute(src, tgt, true, info);
            return generateRouteA1ToB(src, tgt, info);
        case PathGeneratorRouteMode::B_TO_A1:
            if (tgt.id == 101 && src.id >= 0 && src.row_id >= 0 && src.row_id < 8)
                return generateA1LaneRoute(tgt, src, false, info);
            return generateRouteBToA1(src, tgt, info);
        case PathGeneratorRouteMode::A2_TO_B:
            return generateRouteA2ToB(src, tgt, info);
        case PathGeneratorRouteMode::B_TO_A2:
            return generateRouteBToA2(src, tgt, info);
        case PathGeneratorRouteMode::AUTO:
            return generateRouteCommon(src, tgt, info);
    }
    return generateRouteCommon(src, tgt, info);
}
