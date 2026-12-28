// SLAM-Former V1.1-long point head, one 16 x 12 patch grid.
struct ConvHead {
    struct Layer { Buf w, b; };
    struct Residual { Layer norm1, expand, norm2, contract; };
    struct Stage { Layer up, filter; Residual blocks[2]; };
    Stage stages[3];
    Layer filter[2], project[2];
    Buf state, hidden, activation, moments;

    explicit ConvHead(GPU& gpu) {
        auto layer = [&](const std::string& name, unsigned out, unsigned in = 1) {
            return Layer{gpu.weight(name + ".weight", in * out), gpu.weight(name + ".bias", out)};
        };
        unsigned in = 1024;
        for (unsigned i = 0; i < 3; ++i) {
            auto name = "point_head.upsample_blocks." + std::to_string(i) + ".";
            unsigned c = 256 >> i;
            auto& s = stages[i];
            s.up = layer(name + "0.0", c, (in+2)*4);
            s.filter = layer(name + "0.1", c, c*9);
            for (unsigned j = 0; j < 2; ++j) {
                auto r = name + std::to_string(j+1) + ".layers.";
                s.blocks[j] = {layer(r+"0", c), layer(r+"2", 2*c, c*9),
                               layer(r+"3", 2*c), layer(r+"5", c, 2*c*9)};
            }
            in = c;
        }
        for (unsigned i = 0; i < 2; ++i) {
            auto name = "point_head.output_block." + std::to_string(i) + ".";
            filter[i] = layer(name+"0", 32, 66*9);
            project[i] = layer(name+"2", 2-i, 32);
        }
        // The 128 x 96 stage has the largest residual and expansion.
        constexpr unsigned n = 128*96*64;
        state = gpu.alloc(n * 2);
        hidden = gpu.alloc(2*n * 2);
        activation = gpu.alloc(224*168*64 * 2);
        moments = gpu.alloc((2*n/2048) * 2*sizeof(float));
    }

    void run(GPU& gpu, Buf patches, Buf xyz) {
        unsigned w = 16, h = 12, in = 1024, c = 256;
        auto conv = [&](const Layer& layer, Buf x, Buf y, unsigned ci, unsigned co, bool add) {
            gpu.dispatch("conv_3x3", {x, layer.w, layer.b, y}, MTLSizeMake(co/32, w*h/32, 1),
                         MTLSizeMake(32,1,1), {w,h,ci,co,add});
        };
        auto norm = [&](const Layer& layer, Buf x, unsigned channels, unsigned groupWidth) {
            unsigned count = w*h*groupWidth/2048;
            auto grid = MTLSizeMake(count, channels/groupWidth, 1);
            auto threads = MTLSizeMake(128,1,1);
            auto params = {channels/4, groupWidth/4, count};
            gpu.dispatch("conv_moments", {x, moments}, grid, threads, params);
            gpu.dispatch("conv_norm_relu", {x, moments, layer.w, layer.b, activation}, grid, threads, params);
        };
        for (const auto& s : stages) {
            gpu.dispatch("conv_up", {patches, s.up.w, s.up.b, hidden}, MTLSizeMake(c/32, w*h/32, 4),
                         MTLSizeMake(32,1,1), {w,h,in,c,0});
            w *= 2;
            h *= 2;
            conv(s.filter, hidden, state, c, c, false);
            for (const auto& r : s.blocks) {
                norm(r.norm1, state, c, c);
                conv(r.expand, activation, hidden, c, 2*c, false);
                norm(r.norm2, hidden, 2*c, 32);
                conv(r.contract, activation, state, 2*c, c, true);
            }
            patches = state;
            in = c;
            c /= 2;
        }
        gpu.dispatch("conv_resize", {state, activation}, MTLSizeMake(224*168*16/128,1,1), MTLSizeMake(128,1,1));
        gpu.dispatch("conv_xyz", {activation,
                     filter[0].w, filter[0].b, project[0].w, project[0].b,
                     filter[1].w, filter[1].b, project[1].w, project[1].b, xyz},
                     MTLSizeMake(1,224*168/32,1), MTLSizeMake(32,1,1));
    }
};
