#include "apartment.hpp"
#include "yaml.hpp"
#include <charconv>
#include <cctype>
#include <map>

#ifndef PLAYPEN_ROOT
#define PLAYPEN_ROOT "."
#endif

namespace environments {
namespace {

using namespace apartment;
using yaml::Node;
using sim::Vec3;
namespace fs = std::filesystem;

Vec3 position(Node node) {
    const auto v = node.items(3);
    return {v[0].number(),v[1].number(),v[2].number()};
}

Vec3 dimensions(Node node) {
    const auto v = node.items(3);
    return {v[0].positive(),v[1].positive(),v[2].positive()};
}

Color color(Node node) {
    const auto s = node.text();
    if (s.size() == 7 && s[0] == '#') {
        Color rgb;
        const auto end = s.data()+s.size();
        auto result = std::from_chars(s.data()+1,end,rgb,16);
        if (result.ec == std::errc{} && result.ptr == end) return rgb;
    }
    node.fail("expected a quoted color such as \"#253348\"");
}

std::vector<Color> palette(Node node) {
    if (node.scalar()) return {color(node)};
    std::vector<Color> result;
    for (auto entry : node.items()) result.push_back(color(entry));
    if (result.empty()) node.fail("expected at least one color");
    return result;
}

Generator generator(Node asset) {
    asset.fields({"name","generator","parameters","collision"});
    if (asset["collision"].text() != "bounding_box") asset["collision"].fail("expected bounding_box");
    Generator result;
    using Kind = Generator::Kind;
    result.kind = asset["generator"].choice<Kind>({{"tied_bag",Kind::bag},{"litter",Kind::litter},
                                                   {"laundry",Kind::laundry}});
    const auto params = asset["parameters"];
    result.colors = palette(params["color"]);
    if (result.kind == Kind::bag) {
        params.fields({"color","folds"});
        if (auto folds = params.find("folds")) {
            const double n = folds.number();
            if (n < 3 || n > 64 || std::floor(n) != n) folds.fail("expected 3 to 64 folds");
            result.folds = int(n);
        }
    } else if (result.kind == Kind::litter) {
        params.fields({"color","labels"});
        result.labels = palette(params["labels"]);
    } else params.fields({"color"});
    return result;
}

struct Part {
    Vec3 base, size;
    Finish finish;
    double tilt;
};

struct Asset {
    std::vector<Part> parts;
    std::optional<Generator> generator;
};

Asset readAsset(const fs::path& directory, const std::string& name) {
    yaml::Document document(directory/(name+".yaml"));
    const auto root = document.root();
    if (root["name"].text() != name) root["name"].fail("expected asset name '" + name + "'");
    if (root.find("generator")) return {{},generator(root)};

    root.fields({"name","parts"});
    Asset asset;
    for (auto part : root["parts"].items()) {
        part.fields({"name","shape","position","size","color","paint","supports_clutter","tilt"});
        if (part["shape"].text() != "box") part["shape"].fail("expected box");
        Finish finish{color(part["color"])};
        if (auto paint = part.find("paint"))
            finish.detail = paint.choice<Detail>({{"solid",Detail::plain},{"monitor",Detail::monitor},
                {"keyboard",Detail::keyboard},{"piano_keys",Detail::piano},{"burners",Detail::burners},
                {"basin",Detail::basin},{"bowl",Detail::bowl},{"quilt",Detail::quilt},
                {"grille",Detail::grille},{"walnut",Detail::walnut},{"granite",Detail::granite},
                {"shaker",Detail::shaker},{"mirror",Detail::mirror},{"pizza",Detail::pizza},
                {"sink",Detail::sink}});
        if (auto support = part.find("supports_clutter"))
            finish.support = support.choice<Support>({{"none",Support::none},{"top",Support::top},{"rim",Support::rim}});
        const auto tilt = part.find("tilt");
        const double angle = tilt ? tilt.number()*sim::pi/180 : 0;
        if (angle != 0 && finish.support != Support::none)
            tilt.fail("clutter requires a horizontal surface");
        asset.parts.push_back({position(part["position"]),dimensions(part["size"]),finish,angle});
    }
    if (asset.parts.empty()) root.fail("expected at least one part");
    return asset;
}

using RoomIds = std::map<std::string,std::size_t>;

std::string displayName(std::string id) {
    for (char& c : id) c = c == '_' ? ' ' : char(std::toupper(static_cast<unsigned char>(c)));
    return id;
}

std::size_t roomIndex(const RoomIds& rooms, const std::string& id, Node source) {
    auto i = rooms.find(id);
    if (i == rooms.end()) source.fail("unknown room '" + id + "'");
    return i->second;
}

void door(Node node, const RoomIds& rooms, IndoorLayout& layout) {
    node.fields({"between","width","height"});
    const auto pair = node["between"].items(2);
    const auto a = roomIndex(rooms,pair[0].text(),pair[0]), b = roomIndex(rooms,pair[1].text(),pair[1]);
    const double width = node["width"].positive(), height = node["height"].positive();
    const auto& first = layout.spaces[a];
    const auto& second = layout.spaces[b];
    const auto delta = second.center-first.center;
    for (int axis : {0,1}) {
        if (std::abs(std::abs(delta[axis])-first.half[axis]-second.half[axis]) > 1e-8) continue;
        // IndoorLayout centers openings on the first room, on both sides of the partition.
        const int across = 1-axis;
        if (width/2 > first.half[across] || std::abs(delta[across])+width/2 > second.half[across] ||
            height >= 2*std::min(first.half.z,second.half.z))
            node.fail("door must fit within the shared wall");
        for (const auto& d : layout.doors)
            if ((d.a == a && d.b == b) || (d.a == b && d.b == a)) node.fail("duplicate door");
        layout.doors.push_back({a,b,axis,delta[axis] > 0 ? 1 : -1,width,height});
        return;
    }
    node.fail("door requires two rooms with a shared wall");
}

void decoration(Node node, const RoomIds& rooms, std::vector<RoomPaint>& paint) {
    node.fields({"surface","paint","position","size"});
    const auto surface = node["surface"].text();
    const auto dot = surface.rfind('.');
    if (dot == std::string::npos) node.fail("expected a surface such as living_room.floor");
    const auto room = roomIndex(rooms,surface.substr(0,dot),node);
    const auto side = surface.substr(dot+1);
    int axis = 2, sign = 0;
    if (side == "east" || side == "west") { axis = 0; sign = side == "east" ? 1 : -1; }
    else if (side == "north" || side == "south") { axis = 1; sign = side == "north" ? 1 : -1; }
    else if (side != "floor") node.fail("unknown surface '" + surface + "'");
    using D = DecorationPaint;
    const auto pattern = node["paint"].choice<D>({{"rug",D::rug},{"runner",D::runner},{"mirror",D::mirror},
        {"window",D::window},{"landscape",D::landscape},{"calendar",D::calendar},{"planet",D::planet},{"sailboat",D::sailboat},
        {"entry_door",D::entryDoor},{"abstract",D::abstract},{"curtains",D::curtains},
        {"television",D::television},{"lit_mirror",D::litMirror},{"carpet",D::carpet},
        {"blinds",D::blinds},{"panel_door",D::panelDoor},{"closet",D::closet},
        {"louver_door",D::louverDoor},{"towel_bar",D::towelBar}});
    const auto p = node["position"].items(2), s = node["size"].items(2);
    paint[room].decorations.push_back({pattern,axis,sign,p[0].number(),p[1].number(),s[0].positive(),s[1].positive()});
}

void levels(Node scene, const RoomIds& rooms, IndoorLayout& layout, ApartmentTrash trash) {
    std::vector<std::optional<double>> values(rooms.size());
    if (auto clutter = scene.find("clutter")) {
        for (auto& [id,node] : clutter.fields()) {
            const double level = node.number();
            if (level < 0 || level > 100) node.fail("expected a clutter level from 0 to 100");
            values[roomIndex(rooms,id,node)] = level;
        }
    }
    double total = 0;
    std::size_t count = 0;
    for (auto& [id,i] : rooms) {
        auto& space = layout.spaces[i];
        if (space.hall) continue;
        auto override = trash.all;
        if (id == "living_room" && trash.livingRoom) override = trash.livingRoom;
        if (id == "kitchen" && trash.kitchen) override = trash.kitchen;
        if (id == "bedroom" && trash.bedroom) override = trash.bedroom;
        if (id == "bathroom" && trash.bathroom) override = trash.bathroom;
        space.trashLevel = override ? *override : values[i].value_or(0);
        total += space.trashLevel;
        ++count;
    }
    const double average = count ? total/count : trash.all.value_or(0);
    for (std::size_t i = 0; i < values.size(); ++i)
        if (layout.spaces[i].hall)
            layout.spaces[i].trashLevel = trash.all ? average : values[i].value_or(average);
}

std::vector<RoomPaint> floorPlan(Node scene, IndoorLayout& layout, ApartmentTrash trash) {
    RoomIds rooms;
    std::vector<RoomPaint> paint;
    for (const auto& [id,node] : scene["rooms"].fields()) {
        if (id.empty()) node.fail("expected a room name");
        node.fields({"bounds","height","hall","floor","tile_size","walls"});
        const auto bounds = node["bounds"].items(4);
        const Vec3 lo{bounds[0].number(),bounds[1].number(),0};
        const Vec3 hi{bounds[2].number(),bounds[3].number(),node["height"].positive()};
        if (lo.x >= hi.x || lo.y >= hi.y) node.fail("expected [min X, min Y, max X, max Y]");
        for (const auto& other : layout.spaces) {
            const auto min = other.center-other.half, max = other.center+other.half;
            if (lo.x < max.x-1e-8 && hi.x > min.x+1e-8 && lo.y < max.y-1e-8 && hi.y > min.y+1e-8)
                node.fail("room overlaps " + other.name);
        }
        const auto hall = node.find("hall");
        const bool corridor = hall ? hall.choice<bool>({{"true",true},{"false",false}}) : id == "hallway";
        rooms.emplace(id,paint.size());
        layout.spaces.push_back({(lo+hi)/2,(hi-lo)/2,corridor,displayName(id)});

        RoomPaint room;
        room.floor = node["floor"].choice<FloorPaint>({{"wood_planks",FloorPaint::wood},
            {"pale_oak",FloorPaint::paleOak},{"tiles",FloorPaint::tiles},{"hex_tiles",FloorPaint::hexTiles},
            {"carpet",FloorPaint::carpet}});
        if (auto tile = node.find("tile_size")) {
            if (room.floor != FloorPaint::tiles && room.floor != FloorPaint::hexTiles)
                tile.fail("tile_size requires a tiled floor");
            room.tileSize = tile.positive();
        }
        room.walls = node["walls"].choice<WallPaint>({{"wallpaper",WallPaint::wallpaper},
            {"paneling",WallPaint::paneling},{"tiles",WallPaint::tiles},
            {"warm_gray",WallPaint::warmGray},{"stone_tiles",WallPaint::stoneTiles}});
        paint.push_back(room);
    }
    if (rooms.empty()) scene.fail("expected at least one room");
    if (auto pad = scene.find("launch_pad")) {
        const auto p = pad.items(2);
        layout.launchPad = {p[0].number(),p[1].number(),0};
    }
    if (std::none_of(layout.spaces.begin(),layout.spaces.end(),[&](const Space& room) {
        const auto d = layout.launchPad-room.center;
        return std::abs(d.x) < room.half.x && std::abs(d.y) < room.half.y;
    })) scene.fail("set launch_pad to an [X, Y] position inside a room");
    if (auto doors = scene.find("doors"))
        for (auto item : doors.items()) door(item,rooms,layout);
    if (auto art = scene.find("decorations"))
        for (auto item : art.items()) decoration(item,rooms,paint);
    levels(scene,rooms,layout,trash);
    return paint;
}

} // namespace

Map indoorMap(Scenario scenario, ApartmentTrash trash, const char* sceneFile) {
    const auto preset = scenario == Scenario::hotel ? "hotel.yaml" : "apartment.yaml";
    const fs::path path = sceneFile ? fs::path(sceneFile) : fs::path(PLAYPEN_ROOT)/"scenes"/preset;
    yaml::Document document(path);
    const auto scene = document.root();
    scene.fields({"assets","launch_pad","rooms","doors","decorations","objects","clutter","clutter_assets"});
    Map map;
    auto rooms = floorPlan(scene,map.indoor,trash);
    map.indoor.enclose(map.obstacles);

    const auto directory = scene.find("assets");
    const auto assetDir = path.parent_path()/(directory ? directory.text() : "../assets");
    std::map<std::string,Asset> assets;
    auto load = [&](const std::string& name, Node reference) -> const Asset& {
        if (name.empty() || name.find_first_of("/\\") != std::string::npos || name.find('\0') != std::string::npos)
            reference.fail("expected an asset name");
        auto [i,inserted] = assets.try_emplace(name);
        if (inserted) i->second = readAsset(assetDir,name);
        return i->second;
    };

    std::vector<Finish> finishes;
    Clutter clutter;
    if (auto objects = scene.find("objects")) {
        for (auto object : objects.items()) {
            object.fields({"asset","position","size","rotation"});
            const auto reference = object["asset"];
            const auto& asset = load(reference.text(),reference);
            const auto origin = position(object["position"]);
            const auto rotation = object.find("rotation");
            if (asset.generator) {
                if (rotation) rotation.fail("rotation requires a box asset");
                clutter.objects.push_back({*asset.generator,origin,dimensions(object["size"])});
                continue;
            }
            if (object.find("size")) object.fail("set box sizes in the asset's parts");
            // Right angles keep all surfaces rectangular on the clutter grid.
            const int degrees = rotation ? rotation.choice<int>({{"0",0},{"90",90},{"180",180},{"270",270}}) : 0;
            const auto turn = sim::Quat::axisAngle({0,0,1},degrees*sim::pi/180);
            map.indoor.furniture.push_back({displayName(reference.text()),origin,map.obstacles.size(),asset.parts.size(),degrees});
            for (const auto& part : asset.parts) {
                sim::Box box{origin+turn.rotate(part.base),part.size/2};
                // Tilt about the part's bottom edge before turning the whole object.
                box.orientation = turn * sim::Quat::axisAngle({1,0,0},part.tilt);
                box.center += box.orientation.rotate({0,0,box.half.z});
                map.obstacles.push_back(box);
                finishes.push_back(part.finish);
            }
        }
    }
    auto scatter = [&](const std::string& name, Node reference) {
        const auto& asset = load(name,reference);
        if (!asset.generator) reference.fail("clutter requires a generated asset");
        if (asset.generator->kind == Generator::Kind::laundry) reference.fail("place laundry under objects");
        auto& slot = asset.generator->kind == Generator::Kind::bag ? clutter.bag : clutter.litter;
        if (slot) reference.fail("duplicate clutter generator");
        slot = asset.generator;
    };
    if (auto generators = scene.find("clutter_assets")) {
        for (auto name : generators.items()) scatter(name.text(),name);
        if (!clutter.bag && !clutter.litter) generators.fail("expected at least one clutter asset");
    } else if (std::any_of(map.indoor.spaces.begin(),map.indoor.spaces.end(),
                          [](const Space& s) { return s.trashLevel > 0; })) {
        scatter("trash_bag",scene);
        scatter("litter",scene);
    }

    addClutter(map,finishes,clutter);
    applyPaint(map,std::move(rooms),std::move(finishes));
    return map;
}

} // namespace environments
