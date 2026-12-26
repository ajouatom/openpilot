// Some opendbc document names start with the model year code (e.g. CT6-2019).
// Keep the original selection key and use the platform's make for grouping.
export function vehicleMaker(name: string, platform?: string | null) {
  const first = name.split(' ', 1)[0];
  const make = platform?.split('_', 1)[0];
  return make && /-\d{4}$/.test(first) ? make[0] + make.slice(1).toLowerCase() : first;
}
