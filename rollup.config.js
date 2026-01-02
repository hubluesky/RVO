import typescript from "rollup-plugin-typescript2";
import dts from "rollup-plugin-dts";

const input = "src/index.ts";

// Helper to create example configs with external rvo module
function createExampleConfigs(examples) {
    return examples.map(name => ({
        input: `./examples/${name}.ts`,
        output: {
            file: `./dist/examples/${name}.js`,
            format: "es",
            paths: {
                "rvo": "../rvo.js"
            }
        },
        external: ["rvo"],
        plugins: [typescript({
            tsconfig: "tsconfig.json",
            tsconfigOverride: {
                include: [`./examples/${name}.ts`, "./src/**/*"],
                compilerOptions: {
                    declaration: false
                }
            }
        })]
    }));
}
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
},
// Example configs with external rvo module
...createExampleConfigs([
    "types",
    "main",
    "CircleExample",
    "BlockExample",
    "CircleObstacleExample",
    "BlockObstacleExample",
    "AvoidanceWeightExample",
    "LayerExample",
    "QueryNearAgentExample",
    "StaticQueryAgentExample",
    "MassAgentExample",
    "MultiShapeExample"
]),
// Benchmark configs
{
    input: "./benchmark/main.ts",
    output: {
        file: "./dist/benchmark/main.js",
        format: "es",
        paths: {
            "rvo": "../rvo.js"
        }
    },
    external: ["rvo"],
    plugins: [typescript({
        tsconfig: "tsconfig.json",
        tsconfigOverride: {
            include: ["./benchmark/**/*", "./src/**/*", "./packages/**/*"],
            compilerOptions: {
                declaration: false
            }
        }
    })]
}
];