# Register the Tesla Protobuf sources
idf_component_register(SRCS "src/vcsec.pb.c"
                            "src/car_server.pb.c"
                            "src/signatures.pb.c"
                       INCLUDE_DIRS "include"
                       REQUIRES nikas-belogolov__nanopb)