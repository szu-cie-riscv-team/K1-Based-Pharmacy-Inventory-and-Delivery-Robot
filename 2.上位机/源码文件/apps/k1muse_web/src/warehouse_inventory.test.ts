import { strict as assert } from 'node:assert';
import { test } from 'node:test';
import { inventoryTotals, layerInventory, Inventory } from './warehouse_inventory';
import { register } from 'node:module';
register('../test/ignore-css.mjs', import.meta.url);
const { WarehousePanel } = await import('./warehouse');

test('unknown inventory remains distinct from zero and gives a partial subtotal', () => {
  const totals = inventoryTotals([{ drug: 'A', quantity: 0 }, { drug: 'A', quantity: 3 },
    { drug: 'A', quantity: null }, { drug: '', quantity: null }]);
  assert.deepEqual([...totals], [['A', { known: 3, unknown: 1 }]]);
});
test('changed map or drug cannot inherit another quantity', () => {
  const row = { shelf_id: 'A', layer: 1, drug: 'old', quantity: 4 };
  const data = { map_id: 'map', layers: [row] } as Inventory;
  assert.equal(layerInventory(data, 'other', 'A', 1, 'old'), undefined);
  assert.equal(layerInventory(data, 'map', 'A', 1, 'new'), undefined);
  assert.equal(layerInventory(data, 'map', 'A', 1, 'old'), row);
});
test('opening or refreshing during a task only reads inventory even without geometry', async () => {
  Object.defineProperty(globalThis, 'document', { configurable: true, value: { hidden: false } });
  const page: any = Object.create(WarehousePanel.prototype);
  page.connected = page.active = true; page.working = page.inventoryLoading = false; page.op = {};
  page.state = { map_id: 'current', operation_result: JSON.stringify({ web_busy: true, motion_busy: true }) };
  const requests: any[] = [];
  page.request = async (operation: string, args: any) => { requests.push({ operation, args }); return { result: { map_id: 'current', layers: [] } }; };
  page.renderInventory = page.renderStatus = () => {};
  await page.refresh();
  assert.deepEqual(requests, [{ operation: 'inventory_get', args: { map_id: 'current' } }]);
  assert.equal(page.inventory.map_id, 'current');
});
test('inventory can display manager rows before loading warehouse geometry', () => {
  const page: any = Object.create(WarehousePanel.prototype);
  page.connected = true; page.op = {}; page.inventoryVersion = 1; page.view = 'manage';
  page.inventoryFilter = '';
  page.selection = { shelfId: 'A', layer: 1, qr: false };
  page.state = { map_id: 'current', operation_result: JSON.stringify({ web_busy: true }) };
  page.inventory = { map_id: 'current', persisted: true, layers: [{ shelf_id: 'A', layer: 1, drug: 'D', quantity: 3, source: 'scan' }] };
  const elements = new Map<string, any>();
  page.q = (selector: string) => { if (!elements.has(selector)) elements.set(selector, {}); return elements.get(selector); };
  page.renderInventory();
  const html = elements.get('.warehouse-inventory-table').innerHTML;
  assert.match(html, /data-select="A" data-layer="1"/); assert.match(html, /3 盒/);
  assert.equal(elements.get('[data-action="inventory-refresh"]').disabled, false);
});

function warehouseView() {
  const page: any = Object.create(WarehousePanel.prototype);
  page.view = 'configure';page.connected = page.active = page.dirty = true;
  page.inventoryFilter = '';
  page.op = { pending: { requestId: 'unresolved-save' } };
  page.doc = { map_id: 'current', layout: { shelves: [{ id: 'A', levels: [{ layer: 1, drug: 'draft' }] }] } };
  page.baseline = structuredClone(page.doc);page.baseline.layout.shelves[0].levels[0].drug = 'saved';
  page.selection = { shelfId: 'A', layer: 1, qr: false };
  page.catalog = { enter: async () => {} };
  page.render = page.renderStatus = page.viewsChanged = () => {};
  page.ensureScene = async () => {};
  return page;
}
test('switching warehouse views retains draft, original operation and one active scene', async () => {
  const page = warehouseView(), draft = page.doc, pending = page.op.pending;
  page.scene = {};const scene = page.scene;let reads = 0;
  page.readInventory = async () => { reads++; };
  page.request = async () => { throw new Error('view change must not issue a task or mutation'); };
  await page.enter('manage');
  assert.equal(page.visibleDoc, page.baseline);assert.equal(page.level().drug, 'saved');
  await page.enter('configure');
  assert.equal(page.doc, draft);assert.equal(page.level().drug, 'draft');
  assert.equal(page.scene, scene);assert.equal(page.op.pending, pending);assert.equal(reads, 2);
});
test('management refresh preserves an unsaved configuration draft', async () => {
  const page = warehouseView();page.view = 'manage';const draft = page.doc;
  let reads = 0;page.readInventory = async () => { reads++; };
  page.refresh = async () => { throw new Error('must not reload the editor baseline while dirty'); };
  await page.action('refresh');
  assert.equal(page.doc, draft);assert.equal(page.level().drug, 'saved');assert.equal(reads, 1);
});
test('manual quantities use saved drug identity even while a replacement name is drafted', async () => {
  const page = warehouseView();let sent: any;
  page.execute = async (operation: string, args: any) => { sent = { operation, args };return { persisted: true }; };
  page.readInventory = async () => {};
  await page.saveInventory({ dataset: { shelf: 'A', layer: '1' }, previousElementSibling: { value: '4', valueAsNumber: 4 } });
  assert.deepEqual(sent, { operation: 'inventory_set', args: { map_id: 'current', shelf_id: 'A', layer: 1, drug: 'saved', quantity: 4 } });
});
test('management inventory has selection and quantities but no quantity edit controls', () => {
  const page = warehouseView();page.view = 'manage';page.op = {};page.inventoryVersion = 1;
  page.inventory = { map_id: 'current', persisted: true, layers: [{ shelf_id: 'A', layer: 1, drug: 'saved', quantity: 3 }] };
  const elements = new Map<string, any>();
  page.q = (selector: string) => { if (!elements.has(selector)) elements.set(selector, {});return elements.get(selector); };
  page.renderInventory();
  const html = elements.get('.warehouse-inventory-table').innerHTML;
  assert.match(html, /data-select="A"/);assert.match(html, /saved/);assert.match(html, /3 盒/);
  assert.doesNotMatch(html, /draft|data-quantity|inventory-save/);
});

test('prescription saves the existing cart and preserves both numeric strings', async () => {
  const page = warehouseView();
  page.fetchItems = new Map([['酒精', 2]]);
  const fields: Record<string, any> = {
    '[data-control="order-no"]': { value: '0123' },
    '[data-control="phone-tail"]': { value: '0086' },
    '[data-action="prescription-record"]': { disabled: false },
    '.warehouse-prescription-status': {},
    '.warehouse-prescription-list': {}
  };
  page.q = (selector: string) => fields[selector];
  let sent: any;
  page.prescriptionOrders = [{ order_no: '0122', phone_tail: '1234', status: 'unclaimed', items: [] }];
  page.execute = async (operation: string, args: any) => { sent = { operation, args }; return { ...args, status: 'unclaimed' }; };
  await page.action('prescription-record');
  assert.deepEqual(sent, { operation: 'prescription_record',
    args: { order_no: '0123', phone_tail: '0086', items: [{ drug_name: '酒精', quantity: 2 }] } });
  assert.equal(page.fetchItems.size, 0);
  assert.deepEqual(page.prescriptionOrders.map((order: any) => order.order_no), ['0122', '0123']);
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /0123.*0086.*酒精 × 2.*待领取/);
});

test('clear delivered replaces the list with the remaining server records', async () => {
  const page = warehouseView();
  const fields: Record<string, any> = { '[data-action="prescription-clear-delivered"]': { disabled: false },
    '.warehouse-prescription-status': {}, '.warehouse-prescription-list': {} };
  page.q = (selector: string) => fields[selector];
  const order = { order_no: '0123', phone_tail: '0086', status: 'unclaimed', items: [] };
  page.prescriptionOrders = [{ ...order, order_no: '0122', status: 'delivered' }, order];
  page.execute = async (operation: string) => {
    assert.equal(operation, 'prescription_clear_delivered');
    return { orders: [order], removed: 1 };
  };
  await page.action('prescription-clear-delivered');
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /0123.*待领取/);
  assert.doesNotMatch(fields['.warehouse-prescription-list'].innerHTML, /0122/);
  assert.match(fields['.warehouse-prescription-status'].textContent, /已清除 1 条/);
});

test('clear all replaces the list and reports total removed', async () => {
  const page = warehouseView();
  const fields: Record<string, any> = { '[data-action="prescription-clear-all"]': { disabled: false },
    '.warehouse-prescription-status': {}, '.warehouse-prescription-list': {} };
  page.q = (selector: string) => fields[selector];
  page.prescriptionOrders = [
    { order_no: '0123', phone_tail: '0086', status: 'unclaimed', items: [] },
    { order_no: '0456', phone_tail: '0086', status: 'incomplete', items: [] }
  ];
  page.execute = async (operation: string) => {
    assert.equal(operation, 'prescription_clear_all');
    return { orders: [], removed: 2 };
  };
  await page.action('prescription-clear-all');
  assert.match(fields['.warehouse-prescription-status'].textContent, /已清除 2 条药单记录/);
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /暂无药单/);
});

test('pending prescription can be manually confirmed picked', async () => {
  const page = warehouseView();
  const fields: Record<string, any> = { '.warehouse-prescription-status': {}, '.warehouse-prescription-list': {} };
  page.q = (selector: string) => fields[selector];
  const order = { order_no: '0123', phone_tail: '0086', status: 'unclaimed',
    items: [{ drug_name: '酒精', quantity: 1 }] };
  const incomplete = { ...order, order_no: '0456', status: 'incomplete' };
  page.prescriptionOrders = [order, incomplete];
  page.renderPrescriptionOrders();
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /data-action="prescription-picked" data-order="0123">已取/);
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /data-action="prescription-picked" data-order="0456">已取/);
  let sent: any;
  page.execute = async (operation: string, args: any) => {
    sent = { operation, args };
    return { ...order, status: 'delivered' };
  };
  await page.action('prescription-picked', undefined, '0123');
  assert.deepEqual(sent, { operation: 'prescription_mark_picked', args: { order_no: '0123' } });
  assert.match(fields['.warehouse-prescription-status'].textContent, /已确认取药成功/);
  assert.doesNotMatch(fields['.warehouse-prescription-list'].innerHTML, /data-action="prescription-picked" data-order="0123"/);
  assert.match(fields['.warehouse-prescription-list'].innerHTML, /已取药/);
});

test('fetch count changes refresh inventory without rebuilding 3D or repeating reads on the same feedback', () => {
  Object.defineProperty(globalThis, 'document', { configurable: true, value: { hidden: false } });
  const page = warehouseView();page.renderMap = () => {};let reads = 0;
  page.readInventory = async () => { reads++; };
  page.updateScene = () => { throw new Error('feedback must not rebuild geometry'); };
  const state = { operation_id: 'fetch', operation_result: JSON.stringify({ operation: 'fetch_drug', status: 'running', fetched_quantity: 1 }) };
  page.setState(state);page.setState(state);
  assert.equal(reads, 1);
});

test('saving a new layer immediately updates the saved inventory list', () => {
  const page = warehouseView();page.op = {};page.inventoryVersion = 1;
  page.doc.revision = page.baseline.revision = 1;page.pendingVersion = page.editVersion = 1;
  const elements = new Map<string, any>();
  page.q = (selector: string) => { if (!elements.has(selector)) elements.set(selector, {});return elements.get(selector); };
  page.render = () => page.renderInventory();page.render();
  page.doc.layout.shelves[0].levels.push({ layer: 2, drug: 'new-layer' });
  assert.doesNotMatch(elements.get('.warehouse-inventory-table').innerHTML, /new-layer/);
  page.applySync({ map_id: 'current', synced_revision: 2 });
  assert.match(elements.get('.warehouse-inventory-table').innerHTML, /new-layer/);
});
