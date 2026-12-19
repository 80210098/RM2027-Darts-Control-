# 只使用本仓库的版本，源代码压缩包不能借用父目录的 Git 信息。
set(revision "source-archive")
if(EXISTS ".git")
    execute_process(COMMAND git describe --always --dirty --abbrev=12 --match ""
                    OUTPUT_VARIABLE version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(version MATCHES "^[0-9a-f]+(-dirty)?$")
        set(revision "${version}")
    endif()
endif()
string(TIMESTAMP timestamp "%Y-%m-%dT%H:%M:%SZ" UTC)
file(WRITE "${OUTPUT}" "#define DART_BUILD_VERSION \"${revision}\"\n#define DART_BUILD_TIME \"${timestamp}\"\n")
