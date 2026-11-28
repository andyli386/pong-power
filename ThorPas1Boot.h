// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
namespace ThorPas1 {
constexpr uint64_t Base=0x9fd00000,Bytes=0x3100000;
constexpr unsigned MetadataBytes=5404,AllocationBytes=8192;
enum class Stage { Inputs, Metadata, Edge, LoadOn, Rails, Cold, Init, Setup, Segments, ColdAfterLoad, Auth, Ready, Live };
template<class Ops> Stage start(Ops &o) {
    if (!o.inputs()) return Stage::Inputs;
    if (!o.metadata()) return Stage::Metadata;
    if (!o.prepare()) return Stage::Edge;
    if (!o.on()) return Stage::LoadOn;
    if (!o.rails()) return Stage::Rails;
    if (!o.cold()) return Stage::Cold;
    if (!o.init()) return Stage::Init;
    if (!o.setup()) return Stage::Setup;
    if (!o.load()) return Stage::Segments;
    if (!o.cold()) return Stage::ColdAfterLoad;
    if (!o.auth()) return Stage::Auth;
    if (!o.ready()) return Stage::Ready;
    o.notify();
    return Stage::Live;
}
}
