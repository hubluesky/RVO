import typescript from '@rollup/plugin-typescript';
import dts from 'rollup-plugin-dts';
import alias from '@rollup/plugin-alias';
import path from 'path';
import { fileURLToPath } from 'url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

// Path alias configuration
const aliasPlugin = alias({
    entries: [
        { find: '@spatial', replacement: path.resolve(__dirname, 'src/spatial') },
        { find: '@simulation', replacement: path.resolve(__dirname, 'src/simulation') },
        { find: '@collision', replacement: path.resolve(__dirname, 'src/collision') },
        { find: '@pathfinding', replacement: path.resolve(__dirname, 'src/pathfinding') },
        { find: '@utils', replacement: path.resolve(__dirname, 'src/utils') }
    ]
});

const input = 'src/index.ts';

export default [
    // 1. Build main library
    {
        input: input,
        output: {
            file: './dist/rvo.js',
            format: 'es',
        },
        plugins: [
            aliasPlugin,
            typescript({
                tsconfig: './tsconfig.json',
                compilerOptions: {
                    declaration: false,
                    paths: {}
                },
                include: ['./src/**/*']
            })
        ]
    },
    // 2. Generate type definitions
    {
        input: input,
        output: {
            file: './dist/rvo.d.ts',
            format: 'es',
        },
        plugins: [dts()]
    },
    // 3. Build shared examples modules
    ...createExampleConfigs([
        'shared/types',
        'shared/TrapGeometry',
        'shared/CanvasDrawing',
        'shared/ShapeRenderer',
        'shared/VelocityController',
        'shared/GoalManager',
        'shared/AgentSemantics',
        'shared/VisualizationEngine',
        'main'
    ]),
    // 4. Build example files in categorized directories
    ...createExampleConfigs([
        'basic/CircleExample',
        'basic/BlockExample',
        'obstacles/CircleObstacleExample',
        'obstacles/BlockObstacleExample',
        'advanced/MultiShapeExample',
        'advanced/MassAgentExample',
        'features/LayerExample',
        'features/QueryNearAgentExample',
        'features/StaticQueryAgentExample',
        'features/AvoidanceWeightExample'
    ]),
    // 5. Build benchmark
    {
        input: './benchmark/main.ts',
        output: {
            file: './dist/benchmark/main.js',
            format: 'es',
            paths: { 'rvo': '../rvo.js' }
        },
        external: ['rvo'],
        plugins: [
            aliasPlugin,
            typescript({
                tsconfig: './tsconfig.json',
                compilerOptions: {
                    declaration: false,
                    paths: {}
                },
                include: ['./benchmark/**/*', './src/**/*']
            })
        ]
    }
];

function createExampleConfigs(examples) {
    return examples.map(name => {
        const depth = name.split('/').length;
        const prefix = '../'.repeat(depth);

        return {
            input: `./examples/${name}.ts`,
            output: {
                file: `./dist/examples/${name}.js`,
                format: 'es',
                paths: { 'rvo': `${prefix}rvo.js` }
            },
            external: ['rvo'],
            plugins: [
                aliasPlugin,
                typescript({
                    tsconfig: './tsconfig.json',
                    compilerOptions: {
                        declaration: false,
                        paths: {}
                    }
                })
            ]
        };
    });
}
