// Point head for one frame. Keep channels contiguous throughout and use
// Winograd F(4x4, 3x3) for all the stride-one convolutions. Each 4x4 tile
// takes 36 channel products instead of 144. Transforms and sums stay FP32.
class ConvHead {
    using V = __m512;
    struct Residual { Affine norm1, expand, norm2, contract; };
    struct Stage { Affine up, filter; Residual blocks[2]; };
    Stage stages[3];
    Affine final;
    float project[3][32], offset[3];

    // Keep the two workspaces in L3. The widest layer has just 48 tiles
    // at 512 channels. Later layers have at most 256 channels. Offset
    // successive transform planes by a cache line to avoid set conflicts.
    static constexpr unsigned window = 96, maxPlane = window*256+16;
    struct alignas(64) Scratch {
        float state[128*96*64], hidden[pixels*64], activation[pixels*80];
        float input[36*maxPlane], output[36*maxPlane];
    };
    std::unique_ptr<Scratch> work{new Scratch};

    // The 36 planes of G*g*G^T are independent small matrix products.
    // Within each plane pack the output channels in blocks of 32.
    static Affine transform(Affine filter, unsigned in, unsigned out) {
        constexpr float g[6][3] = {
            {0.25f,0,0}, {-1.f/6,-1.f/6,-1.f/6}, {-1.f/6,1.f/6,-1.f/6},
            {1.f/24,1.f/12,1.f/6}, {1.f/24,-1.f/12,1.f/6}, {0,0,1}
        };
        const unsigned size = in*out;
        Floats packed(36*size);
        for (unsigned y=0; y<6; ++y) for (unsigned x=0; x<6; ++x) {
            float* dst = packed.data()+(y*6+x)*size;
            for (unsigned j=0; j<out; j+=32) for (unsigned k=0; k<in; ++k) {
                for (unsigned c=0; c<32; c+=16) {
                    const float* w = filter.w.data()+k*out+j+c;
                    V sum = _mm512_setzero_ps();
                    for (unsigned r=0; r<3; ++r) for (unsigned s=0; s<3; ++s)
                        sum += _mm512_loadu_ps(w+(3*r+s)*size)*_mm512_set1_ps(g[y][r]*g[x][s]);
                    _mm512_storeu_ps(dst+c,sum);
                }
                dst += 32;
            }
        }
        filter.w.swap(packed);
        return filter;
    }

    // Each grid and the window size are multiples of 12 tiles. Keep all
    // 24 sums in registers and reuse broadcasts for both halves of W.
    static void multiply(const float* a, const float* w, float* dst,
                         size_t rows, size_t in, size_t out) {
        for (size_t r=0; r<rows; r+=12) {
            V lo[12]{}, hi[12]{};
            for (size_t k=0; k<in; ++k) {
                V u = _mm512_loadu_ps(w+32*k), v = _mm512_loadu_ps(w+32*k+16);
                #pragma GCC unroll 12
                for (unsigned i=0; i<12; ++i) {
                    V x = _mm512_set1_ps(a[(r+i)*in+k]);
                    lo[i] = _mm512_fmadd_ps(x,u,lo[i]);
                    hi[i] = _mm512_fmadd_ps(x,v,hi[i]);
                }
            }
            for (unsigned i=0; i<12; ++i) {
                _mm512_storeu_ps(dst+(r+i)*out,lo[i]);
                _mm512_storeu_ps(dst+(r+i)*out+16,hi[i]);
            }
        }
    }

    static void forward1d(const V* d, V* t) {
        V e = d[4]-4.f*d[2], o = d[3]-4.f*d[1];
        V a = d[4]-d[2], b = 2.f*(d[3]-d[1]);
        t[0] = a+4.f*(d[0]-d[2]);
        t[1] = e+o;
        t[2] = e-o;
        t[3] = a+b;
        t[4] = a-b;
        t[5] = d[5]-d[3]-4.f*(d[3]-d[1]);
    }

    static void inverse1d(const V* d, V* t) {
        V a = d[1]+d[2], b = d[1]-d[2], c = d[3]+d[4], e = d[3]-d[4];
        t[0] = d[0]+a+c;
        t[1] = b+2.f*e;
        t[2] = a+4.f*c;
        t[3] = d[5]+b+8.f*e;
    }

    static void packTile(const float* x, float* dst, int w, int h, int in,
                         int tile, unsigned pitch) {
        int col = tile%(w/4)*4, row = tile/(w/4)*4;
        int ix[6], iy[6];
        for (int i=0; i<6; ++i) {
            ix[i] = std::clamp(col+i-1,0,w-1)*in;
            iy[i] = std::clamp(row+i-1,0,h-1)*w*in;
        }
        for (int c=0; c<in; c+=16) {
            V d[6], t[6], tmp[6][6];
            for (int y=0; y<6; ++y) {
                for (int j=0; j<6; ++j) d[j] = _mm512_loadu_ps(x+iy[y]+ix[j]+c);
                forward1d(d,t);
                for (int j=0; j<6; ++j) tmp[j][y] = t[j];
            }
            for (int j=0; j<6; ++j) {
                forward1d(tmp[j],t);
                for (int y=0; y<6; ++y) _mm512_storeu_ps(dst+(y*6+j)*pitch+c,t[y]);
            }
        }
    }

    static void unpackTile(const float* src, float* dst, const float* bias,
                           unsigned w, unsigned out, unsigned pitch, bool add) {
        for (unsigned c=0; c<out; c+=16) {
            V d[6], t[4], tmp[4][6];
            for (int j=0; j<6; ++j) {
                for (int y=0; y<6; ++y) d[y] = _mm512_loadu_ps(src+(y*6+j)*pitch+c);
                inverse1d(d,t);
                for (int y=0; y<4; ++y) tmp[y][j] = t[y];
            }
            V b = _mm512_loadu_ps(bias+c);
            for (int y=0; y<4; ++y) {
                inverse1d(tmp[y],t);
                for (int j=0; j<4; ++j) {
                    float* p = dst+(y*w+j)*out+c;
                    V v = t[j]+b;
                    if (add) v += _mm512_loadu_ps(p);
                    _mm512_storeu_ps(p,v);
                }
            }
        }
    }

    void conv(Pool& pool, const Affine& f, const float* x, float* y,
              unsigned w, unsigned h, unsigned in, unsigned out, bool add=false) {
        unsigned tiles = w*h/16;
        for (unsigned first=0; first<tiles; first+=window) {
            unsigned n = std::min(window,tiles-first);
            unsigned srcPitch = n*in+16, dstPitch = n*out+16;
            pool.parallel(n,[&](unsigned i) {
                packTile(x,work->input+i*in,w,h,in,first+i,srcPitch);
            });
            pool.parallel(36,[&](unsigned plane) {
                for (unsigned j=0; j<out; j+=32)
                    multiply(work->input+plane*srcPitch,f.w.data()+(plane*out+j)*in,
                             work->output+plane*dstPitch+j,n,in,out);
            });
            pool.parallel(n,[&](unsigned i) {
                unsigned tile = first+i;
                unsigned pixel = (tile/(w/4)*w+tile%(w/4))*4;
                unpackTile(work->output+i*out,y+pixel*out,f.b.data(),w,out,dstPitch,add);
            });
        }
    }

    static void uv(float* dst, unsigned x, unsigned y, unsigned w, unsigned h) {
        dst[0] = ((x+0.5f)/w-0.5f)*1.6f;
        dst[1] = ((y+0.5f)/h-0.5f)*1.2f;
    }

    // The stride-two transpose has four nonoverlapping phases, each a
    // linear projection of the same input concatenated with its UV grid.
    void up(Pool& pool, const Affine& layer, const float* x, unsigned w, unsigned h,
            unsigned in, unsigned out) {
        const unsigned n = w*h;
        pool.parallel(h,[&](unsigned r) {
            for (unsigned c=0; c<w; ++c) {
                unsigned p = r*w+c;
                float* d = work->input+p*(in+2);
                std::copy_n(x+p*in,in,d);
                uv(d+in,c,r,w,h);
            }
        });
        pool.parallel(4*out/32,[&](unsigned i) {
            multiply(work->input,layer.w.data()+i*32*(in+2),
                     work->output+i*32,n,in+2,4*out);
        });
        pool.parallel(h,[&](unsigned r) {
            for (unsigned c=0; c<w; ++c) for (unsigned t=0; t<4; ++t) {
                unsigned p = (r*w+c)*4+t, q = (2*r+t/2)*2*w+2*c+t%2;
                for (unsigned j=0; j<out; ++j)
                    work->hidden[q*out+j] = work->output[p*out+j]+layer.b[j];
            }
        });
    }

    // The first GroupNorm in each residual block has one group. The
    // second has groups of 32 channels. Accumulate spatial slices in
    // parallel, then fold the moments into the affine transform.
    void norm(Pool& pool, const Affine& layer, const float* x, unsigned n,
              unsigned channels, unsigned group) {
        constexpr unsigned slices = 48;
        unsigned count = n/slices, groups = channels/group;
        struct alignas(64) Moments { float sum[16], square[16]; } parts[slices];
        pool.parallel(slices,[&](unsigned i) {
            for (unsigned g=0; g<groups; ++g) {
                V sum = _mm512_setzero_ps(), ss = _mm512_setzero_ps();
                for (unsigned j=0; j<count; ++j) {
                    const float* p = x+(i*count+j)*channels+g*group;
                    for (unsigned k=0; k<group; k+=16) {
                        V v = _mm512_loadu_ps(p+k);
                        sum += v;
                        ss = _mm512_fmadd_ps(v,v,ss);
                    }
                }
                parts[i].sum[g] = _mm512_reduce_add_ps(sum);
                parts[i].square[g] = _mm512_reduce_add_ps(ss);
            }
        });
        alignas(64) float scale[512], shift[512];
        for (unsigned g=0; g<groups; ++g) {
            double sum = 0, ss = 0;
            for (auto& part : parts) {
                sum += part.sum[g];
                ss += part.square[g];
            }
            float mean = sum/(n*group);
            float inv = 1.f/std::sqrt(std::max(float(ss/(n*group))-mean*mean,0.f)+1.e-5f);
            for (unsigned j=g*group; j<(g+1)*group; ++j) {
                scale[j] = layer.w[j]*inv;
                shift[j] = layer.b[j]-mean*scale[j];
            }
        }
        pool.parallel(slices,[&](unsigned i) {
            for (unsigned j=i*count; j<(i+1)*count; ++j)
                for (unsigned k=0; k<channels; k+=16) {
                    unsigned p = j*channels+k;
                    V v = _mm512_fmadd_ps(_mm512_loadu_ps(x+p),_mm512_load_ps(scale+k),
                                          _mm512_load_ps(shift+k));
                    _mm512_storeu_ps(work->activation+p,_mm512_max_ps(v,_mm512_setzero_ps()));
                }
        });
    }

    void resize(Pool& pool) {
        pool.parallel(height,[&](unsigned y) {
            for (unsigned x=0; x<width; ++x) {
                float u = std::max((x+0.5f)*(4.f/7)-0.5f,0.f);
                float v = std::max((y+0.5f)*(4.f/7)-0.5f,0.f);
                unsigned col = unsigned(u), row = unsigned(v);
                const float* a = work->state+(row*128+col)*64;
                unsigned dx = col<127 ? 64 : 0, dy = row<95 ? 128*64 : 0;
                float* dst = work->activation+(y*width+x)*80;
                for (unsigned j=0; j<64; j+=16) {
                    V tl = _mm512_loadu_ps(a+j), bl = _mm512_loadu_ps(a+dy+j);
                    V top = tl+(u-col)*(_mm512_loadu_ps(a+dx+j)-tl);
                    V bot = bl+(u-col)*(_mm512_loadu_ps(a+dy+dx+j)-bl);
                    _mm512_storeu_ps(dst+j,top+(v-row)*(bot-top));
                }
                _mm512_storeu_ps(dst+64,_mm512_setzero_ps());
                uv(dst+64,x,y,width,height);
            }
        });
    }

public:
    explicit ConvHead(Weights& weights) {
        unsigned in = 1024;
        for (unsigned i=0; i<3; ++i) {
            auto name = "point_head.upsample_blocks."+std::to_string(i)+".";
            unsigned c = 256>>i;
            auto& s = stages[i];
            s.up = Affine(weights,name+"0.0",c,(in+2)*4);
            Floats packed(s.up.w.size());
            for (unsigned t=0; t<4; ++t)
                for (unsigned j=0; j<c; j+=32)
                    for (unsigned k=0; k<in+2; ++k)
                        std::copy_n(s.up.w.data()+(t*(in+2)+k)*c+j,32,
                                    packed.data()+(t*c+j)*(in+2)+k*32);
            s.up.w.swap(packed);
            s.filter = transform(Affine(weights,name+"0.1",c,c*9),c,c);
            for (unsigned j=0; j<2; ++j) {
                auto r = name+std::to_string(j+1)+".layers.";
                s.blocks[j] = {Affine(weights,r+"0",c),
                               transform(Affine(weights,r+"2",2*c,c*9),c,2*c),
                               Affine(weights,r+"3",2*c),
                               transform(Affine(weights,r+"5",c,2*c*9),2*c,c)};
            }
            in = c;
        }

        // Concatenate XY and Z filters to reuse the last input transform.
        // The last vector carries UV and zero padding.
        Affine combined;
        combined.w.resize(9*80*64);
        combined.b.resize(64);
        for (unsigned i=0; i<2; ++i) {
            auto name = "point_head.output_block."+std::to_string(i)+".";
            Affine f(weights,name+"0",32,66*9);
            Affine p(weights,name+"2",2-i,32);
            for (unsigned t=0; t<9; ++t) for (unsigned k=0; k<66; ++k)
                std::copy_n(f.w.data()+(t*66+k)*32,32,combined.w.data()+(t*80+k)*64+i*32);
            std::copy_n(f.b.data(),32,combined.b.data()+i*32);
            for (unsigned d=0; d<2-i; ++d) {
                offset[2*i+d] = p.b[d];
                for (unsigned k=0; k<32; ++k) project[2*i+d][k] = p.w[k*(2-i)+d];
            }
        }
        final = transform(std::move(combined),80,64);
    }

    void run(Pool& pool, const float* patches, float* xyz) {
        unsigned w = 16, h = 12, in = 1024, c = 256;
        for (const auto& s : stages) {
            up(pool,s.up,patches,w,h,in,c);
            w *= 2;
            h *= 2;
            conv(pool,s.filter,work->hidden,work->state,w,h,c,c);
            for (const auto& r : s.blocks) {
                norm(pool,r.norm1,work->state,w*h,c,c);
                conv(pool,r.expand,work->activation,work->hidden,w,h,c,2*c);
                norm(pool,r.norm2,work->hidden,w*h,2*c,32);
                conv(pool,r.contract,work->activation,work->state,w,h,2*c,c,true);
            }
            patches = work->state;
            in = c;
            c /= 2;
        }

        resize(pool);
        conv(pool,final,work->activation,work->hidden,width,height,80,64);
        pool.parallel(height,[&](unsigned y) {
            for (unsigned i=y*width; i<(y+1)*width; ++i) {
                float raw[3];
                for (unsigned j=0; j<3; ++j) {
                    const float* a = work->hidden+i*64+(j==2 ? 32 : 0);
                    V lo = _mm512_max_ps(_mm512_loadu_ps(a),_mm512_setzero_ps());
                    V hi = _mm512_max_ps(_mm512_loadu_ps(a+16),_mm512_setzero_ps());
                    V sum = lo*_mm512_loadu_ps(project[j])+hi*_mm512_loadu_ps(project[j]+16);
                    raw[j] = _mm512_reduce_add_ps(sum)+offset[j];
                }
                float z = std::exp(std::min(raw[2],15.f));
                xyz[i*3] = raw[0]*z;
                xyz[i*3+1] = raw[1]*z;
                xyz[i*3+2] = z;
            }
        });
    }
};
