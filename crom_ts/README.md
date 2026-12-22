# crom_ts

The TypeScript API of CROM, for Node: `@crom/node` (the C interface of the core, through
`koffi`) and `@crom/types` (the messages in CDR and the answers of the tools, with nothing
native, also for a browser). It is built where Node is installed; without it the package is
skipped and the rest of the workspace builds.

```cmake
find_package(crom_ts QUIET)
if(crom_ts_AVAILABLE)
  crom_ts_add_program(talker_ts ts/talker.ts TYPES example_interfaces/msg/String)
endif()
```

The reference is [docs/api-typescript.md](../docs/api-typescript.md).
