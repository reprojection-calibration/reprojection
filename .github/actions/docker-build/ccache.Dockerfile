# The GitHub cache used by docker (type=gha) only keeps image layers. It does not keep cache mounts, and that is where
# ccache stores its files. Therefore the docker-build action uses this file to copy the compiler cache into docker before
# the build (load-stage) and back out after the build (save-stage). The actions/cache action keeps it between the runs.
#
# NOTE(Jack): The commonly used action for this is https://github.com/reproducible-containers/buildkit-cache-dance and
# we copy its idea here. We do not use it because we only need to copy one directory, which is cheap to do ourselves and
# saves us a third party dependency. It also lets us save the compiler cache when the build fails, which the action does
# not do by default. What we do not have are its other features, for example finding the cache mounts in the Dockerfile
# automatically, handling multiple cache mounts or changing the file ownership. If we ever need those we should use it!
#
# WARN(Jack): Do not build this with --no-cache, because that also empties the cache mount!
FROM busybox:1@sha256:850f8d5ddea5167d5818f023fbbf809d9dcffc9d3c844e597e26b27b401ab7d5 AS base-stage


FROM base-stage AS load-stage

RUN --mount=type=cache,target=/ccache \
    --mount=type=bind,target=/restored \
    cp -a /restored/. /ccache/


FROM base-stage AS copy-stage

RUN --mount=type=cache,target=/ccache \
    cp -a /ccache /saved


FROM scratch AS save-stage

COPY --from=copy-stage /saved /
