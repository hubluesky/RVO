// 测试 layer mask 配置
console.log('=== Layer Mask 配置测试 ===\n');

const Layer = {
    Layer1: 0,
    Layer2: 1,
    Layer3: 2,
    Layer4: 3,
};

// 模拟 initLayerMatrix 逻辑
const matrix = [
    [Layer.Layer1, Layer.Layer3],  // Layer 0 配置
    [Layer.Layer2, Layer.Layer3],  // Layer 1 配置
    [Layer.Layer3, Layer.Layer2, Layer.Layer1],  // Layer 2 配置
    [],  // Layer 3 配置
];

const layerMasks = [];
for (let i = 0; i < matrix.length; i++) {
    let mask = 0;
    for (let j = 0; j < matrix[i].length; j++) {
        mask |= 1 << matrix[i][j];
    }
    layerMasks[i] = mask;
    console.log(`Layer ${i}: mask = ${mask} (0b${mask.toString(2).padStart(4, '0')})`);
    console.log(`  配置: [${matrix[i].join(', ')}]`);
}

console.log('\n=== 交互检查 ===\n');

function canInteract(layer1, layer2, layerMasks) {
    const mask = layerMasks[layer1];
    const check = (mask & (1 << layer2)) !== 0;
    return check;
}

// 测试 Layer1(0) 与 Layer1(0) 能否交互
const result = canInteract(0, 0, layerMasks);
console.log(`Layer.Layer1(0) 与 Layer.Layer1(0) 能否交互？`);
console.log(`  mask[0] = ${layerMasks[0]} (0b${layerMasks[0].toString(2).padStart(4, '0')})`);
console.log(`  check bit 0: (${layerMasks[0]} & (1 << 0)) = ${layerMasks[0] & 1}`);
console.log(`  结果: ${result ? '✅ 可以交互' : '❌ 不能交互'}`);

console.log('\n=== 测试完成 ===');
