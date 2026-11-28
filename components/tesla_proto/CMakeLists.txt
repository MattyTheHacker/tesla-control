# Register the Tesla Protobuf sources
# All .pb.c files are built, as the messages reference each other across files
idf_component_register(SRC_DIRS "src"
                       INCLUDE_DIRS "include"
                       REQUIRES nikas-belogolov__nanopb)