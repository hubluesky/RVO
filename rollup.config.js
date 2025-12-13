import typescript from "rollup-plugin-typescript2";
import dts from "rollup-plugin-dts";

const input = "src/Index.ts";
const outputName = "rvo";

export default [{
    input: input,
    output: {
        // sourcemap: "inline",
        file: `./dist/${outputName}.js`,
        format: "es",
        // name: 'rvo',
    },
    plugins: [
        typescript({
            tsconfig: "tsconfig.json",
            tsconfigOverride: { compilerOptions: { declaration: false, paths: {} }, include: ["./src"] }
        })
    ]
}, {
    input: input,
    output: {
        file: `./dist/${outputName}.d.ts`,
        format: "es",
    },
    plugins: [dts()]
}, {
    input: "./TestSpatialIndex.ts",
    output: {
        file: `./dist/TestSpatialIndex.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./TestSpatialIndex.ts", "./src/**/*", "./packages/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./TestHashGrid.ts",
    output: {
        file: `./dist/TestHashGrid.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./TestHashGrid.ts", "./src/**/*", "./packages/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/CircleExample.ts",
    output: {
        file: `./dist/examples/CircleExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/CircleExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/BlockExample.ts",
    output: {
        file: `./dist/examples/BlockExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/BlockExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/CircleObstacleExample.ts",
    output: {
        file: `./dist/examples/CircleObstacleExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/CircleObstacleExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/BlockObstacleExample.ts",
    output: {
        file: `./dist/examples/BlockObstacleExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/BlockObstacleExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/AvoidanceWeightExample.ts",
    output: {
        file: `./dist/examples/AvoidanceWeightExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/AvoidanceWeightExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/LayerExample.ts",
    output: {
        file: `./dist/examples/LayerExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/LayerExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}, {
    input: "./examples/QueryNearAgentExample.ts",
    output: {
        file: `./dist/examples/QueryNearAgentExample.js`,
        format: "es",
    },
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./examples/QueryNearAgentExample.ts", "./src/**/*"],
            compilerOptions: {
                declaration: false,
                paths: {}
            }
        }
    })]
}
];